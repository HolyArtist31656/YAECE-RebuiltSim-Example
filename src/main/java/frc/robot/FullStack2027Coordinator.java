// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yacsim.core.physics.DynamicWeightTransferModel;
import yacsim.core.physics.PathTrajectoryValidator;
import yacsim.core.physics.PathTrajectoryValidator.TrajectoryWaypoint;
import yacsim.core.physics.PathTrajectoryValidator.ValidationLimits;
import yacsim.core.physics.PathTrajectoryValidator.ValidationReport;
import yacsim.core.physics.TerrainBumpHeightmap;
import yacsim.core.physics.TerrainBumpHeightmap.ChassisTerrainSample;
import yacsim.core.physics.TireSlipCurveModel;
import yacsim.core.physics.TireSlipCurveModel.TreadPreset;
import yaece.perception.GamePieceObservation6DoF;
import yaece.scouting.MatchRoster;
import yaece.scouting.OpponentProfile;
import yaece.scouting.ScoutingPriorRegistry;
import yaece.season.SeasonConfig;
import yaece.tactics.ShotReadinessGate;
import yaece.world.FieldWorldModel;
import yaece.world.WorldSnapshot;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.nav.NavGridJsonLoader;
import yapl.core.safety.CbfObstacleFilter;

/**
 * End-to-end FRC 2027 full-stack coordinator connecting:
 *
 * <ul>
 *   <li><b>YAECE</b>: 3v3 match roster, scouting priors, occlusion-aware FOV negative-observation
 *       clearing, and dynamic post-bump shot readiness gating.
 *   <li><b>YAPL</b>: JSON navgrid loading, BitSet Theta* pathfinding, geometric polyline following,
 *       and polar close-in alignment.
 *   <li><b>YACS</b>: 4-corner dynamic CG weight transfer, Pacejka tire slip curve, terrain bump
 *       heightmap projection, and trajectory feasibility validation.
 * </ul>
 */
public final class FullStack2027Coordinator {
  private static final double DEFAULT_FIELD_LENGTH_M = 16.54;
  private static final double DEFAULT_FIELD_WIDTH_M = 8.21;
  private static final double DEFAULT_ROBOT_MASS_KG = 56.0;
  private static final double DEFAULT_WHEELBASE_M = 0.60;
  private static final double DEFAULT_TRACKWIDTH_M = 0.60;

  /** Aggregated result of a simulated full-stack autonomous drive + validation + shot cycle. */
  public record FullStackCycleReport(
      MotionState finalMotionState,
      Pose2d finalPose,
      ValidationReport physicsValidation,
      int remainingTrackedPieces,
      boolean shotGateReadyBeforeBump,
      boolean shotGateBlockedDuringPostBumpHold) {}

  private final FieldWorldModel worldModel;
  private final FieldWorldModel.CameraFovSpec intakeCamera;
  private final ScoutingPriorRegistry scoutingRegistry;
  private final ShotReadinessGate shotGate;
  private final MotionController pathController;
  private final TerrainBumpHeightmap terrain;
  private final PathTrajectoryValidator trajectoryValidator;

  public FullStack2027Coordinator(SeasonConfig season, String navGridJson) {
    Objects.requireNonNull(season, "season must not be null");
    Objects.requireNonNull(navGridJson, "navGridJson must not be null");

    this.worldModel = new FieldWorldModel(season, 0.45);
    this.intakeCamera =
        FieldWorldModel.CameraFovSpec.of("YallFrontIntakeCam", new Transform3d(), 70.0, 0.4, 5.0);
    this.scoutingRegistry = new ScoutingPriorRegistry();
    this.scoutingRegistry.setMatchRoster(
        MatchRoster.of(2181, List.of(254, 1678), List.of(4414, 6328, 1323)));
    this.scoutingRegistry.registerTeamProfile(OpponentProfile.unknownDefaults(4414));
    this.shotGate = new ShotReadinessGate();

    NavGrid navGrid = NavGridJsonLoader.fromString(navGridJson);
    this.pathController =
        new MotionController(
            new BitSetThetaStarPathfinder(navGrid),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(
                DEFAULT_FIELD_LENGTH_M, DEFAULT_FIELD_WIDTH_M, FlipMode.ROTATIONAL_180),
            () -> false);

    DynamicWeightTransferModel weightTransfer =
        new DynamicWeightTransferModel(DEFAULT_WHEELBASE_M, DEFAULT_TRACKWIDTH_M);
    TireSlipCurveModel tireModel = new TireSlipCurveModel(TreadPreset.NITRILE_CARPET);
    this.terrain =
        new TerrainBumpHeightmap()
            .addCableProtector(
                "CenterCableProtector",
                1.47,
                -DEFAULT_FIELD_WIDTH_M / 2.0,
                2.07,
                DEFAULT_FIELD_WIDTH_M / 2.0,
                0.045);
    this.trajectoryValidator = new PathTrajectoryValidator(weightTransfer, tireModel, terrain);
  }

  /**
   * Executes a full closed-loop simulation cycle: YAPL pathfinds around obstacles to {@code goal},
   * YACS validates the realized trajectory against dynamic CG + tire slip + terrain bumps, and
   * YAECE clears stolen in-FOV pieces and gates shots across bump disturbances.
   */
  public FullStackCycleReport runAutonomousCycle(Pose2d startPose, Pose2d goalPose) {
    Objects.requireNonNull(startPose, "startPose must not be null");
    Objects.requireNonNull(goalPose, "goalPose must not be null");

    // 1. Plan & execute trajectory with YAPL pure-FSM controller while recording YACS waypoints
    MotionConstraints constraints =
        new MotionConstraints(
            3.2,
            3.5,
            Math.toRadians(270.0),
            Math.toRadians(540.0),
            0.05,
            Math.toRadians(3.0),
            0.8,
            5.0);
    pathController.startPathfindToPose(startPose, new ChassisVelocities(), goalPose, constraints);

    Pose2d pose = startPose;
    double prevVx = 0.0;
    double prevVy = 0.0;
    double simTime = 0.0;
    double dt = 0.02;
    double maxDv = constraints.maxLinearAccelMps2() * dt;
    List<TrajectoryWaypoint> realized = new ArrayList<>();
    for (int step = 0; step < 600 && !pathController.isFinished(); step++) {
      ChassisVelocities cmd = pathController.update(pose, dt);
      double dvx = cmd.vx - prevVx;
      double dvy = cmd.vy - prevVy;
      double dvMag = Math.hypot(dvx, dvy);
      if (dvMag > maxDv) {
        double scale = maxDv / dvMag;
        dvx *= scale;
        dvy *= scale;
      }
      prevVx += dvx;
      prevVy += dvy;
      ChassisVelocities v = new ChassisVelocities(prevVx, prevVy, cmd.omega);
      realized.add(new TrajectoryWaypoint(simTime, pose, v));
      pose =
          new Pose2d(
              pose.getX() + v.vx * dt,
              pose.getY() + v.vy * dt,
              pose.getRotation().plus(Rotation2d.fromRadians(v.omega * dt)));
      simTime += dt;
    }

    // 2. Validate realized YAPL trajectory against YACS chassis dynamics, tire slip & terrain
    ValidationReport validation =
        trajectoryValidator.validate(
            realized,
            DEFAULT_ROBOT_MASS_KG,
            new Translation3d(0.0, 0.0, 0.28),
            ValidationLimits.FRC_DEFAULT);

    // 3. Project final pose onto YACS terrain and run YAECE FOV clearing + dynamic shot gate
    ChassisTerrainSample terrainSample =
        terrain.projectPoseToTerrain(pose, DEFAULT_WHEELBASE_M, DEFAULT_TRACKWIDTH_M);
    Pose3d pose3d = terrainSample.pose3d();
    worldModel.updateEgoPose(pose3d, 1.00);
    // Seed a piece directly ahead of the robot inside the camera frustum
    Translation2d ahead = pose.getTranslation().plus(new Translation2d(2.0, pose.getRotation()));
    worldModel.addGamePieceObservations(
        List.of(
            GamePieceObservation6DoF.field6DoF(
                0,
                new Pose3d(new Translation3d(ahead.getX(), ahead.getY(), 0.06), Rotation3d.ZERO),
                0.95,
                1.00)));
    worldModel.step(1.00);

    // Two empty frames from front camera clear the stolen piece
    worldModel.updateEgoPose(pose3d, 1.02);
    worldModel.recordEmptyCameraObservation(intakeCamera, 1.02);
    worldModel.step(1.02);
    worldModel.updateEgoPose(pose3d, 1.04);
    worldModel.recordEmptyCameraObservation(intakeCamera, 1.04);
    WorldSnapshot clearedSnap = worldModel.step(1.04);

    // Evaluate YAECE dynamic shot gate before and immediately after a bump impulse
    shotGate.evaluateDynamic(pose3d, pose3d, 4.0, 0.2, true, 1.00, 1.00, false, 0.0, false, false);
    boolean readyBeforeBump =
        shotGate
            .evaluateDynamic(pose3d, pose3d, 4.0, 0.2, true, 1.05, 1.04, false, 0.05, false, false)
            .readyToScore();

    shotGate.recordChassisAccelerationG(2.4, 1.06);
    boolean blockedAfterBump =
        !shotGate
            .evaluateDynamic(pose3d, pose3d, 4.0, 0.2, true, 1.10, 1.08, false, 0.04, false, false)
            .readyToScore();

    return new FullStackCycleReport(
        pathController.getState(),
        pose,
        validation,
        clearedSnap.gamePieces().size(),
        readyBeforeBump,
        blockedAfterBump);
  }

  public ScoutingPriorRegistry getScoutingRegistry() {
    return scoutingRegistry;
  }
}
