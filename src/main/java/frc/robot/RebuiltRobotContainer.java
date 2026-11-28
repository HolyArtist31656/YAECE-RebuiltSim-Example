// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import frc.robot.sim.RebuiltFieldSimulator;
import frc.robot.sim.RebuiltShiftSchedule;
import frc.robot.subsystems.SimFuelMechanism;
import frc.robot.subsystems.SimSwerveSubsystem;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import yaece.bridges.TelemetryVerbosity;
import yaece.bridges.YamsSwerveHooks;
import yaece.commands3.YaeceCommandFactory;
import yaece.commands3.YaeceExecutionHooks;
import yaece.console.PlayMode;
import yaece.ledger.OptimizationObjective;
import yaece.perception.GamePieceObservation6DoF;
import yaece.perception.RobotObservation;
import yaece.replay.RecordedTick;
import yaece.replay.YaeceInputRecorder;
import yaece.scouting.ScoutingPriorRegistry;
import yaece.season.AllianceSide;
import yaece.season.DefenseStrategyMode;
import yaece.season.SeasonConfig;
import yaece.tactics.EncounterIntent;
import yaece.tactics.FieldPathfinder;
import yaece.tactics.HazardAutoTuck;
import yaece.tactics.PolarAutoAlignController;
import yaece.tactics.RobotKinematicsSpec;
import yaece.tactics.ShootOnTheMoveSolver;
import yaece.tactics.TacticalRecommendation;
import yaece.tactics.YaeceDiagnostic;
import yaece.tactics.YaeceEngine;
import yaece.world.TrackedRobot;

/**
 * Complete example WPILib 2027 RobotContainer wiring YAECE ({@code v2027.4.0-alpha1}) Phases 1-8:
 * boot-time {@link YaeceDiagnostic}, {@link FieldPathfinder} obstacle-avoidance around 2026 REBUILT
 * Hubs/Towers/Trench Pillars, {@link HazardAutoTuck}, {@link ScoutingPriorRegistry}, {@link
 * PolarAutoAlignController}, {@link ShootOnTheMoveSolver}, {@link YaeceInputRecorder}, and live
 * AdvantageScope NT4 3D telemetry.
 */
public final class RebuiltRobotContainer {
  private static final String DEFAULT_SCOUTING_JSON =
      """
      {
        "teams": [
          {
            "teamNumber": 254,
            "role": "PRIMARY_SCORER",
            "expectedPointsPerMinute": 42.0,
            "preferredSiteThreatMultiplier": 1.25,
            "maxSpeedMps": 5.2,
            "defenseSusceptibility": 1.2,
            "preferredSiteIds": ["alliance_hub_close", "alliance_hub_far_south"]
          },
          {
            "teamNumber": 1678,
            "role": "ENDGAME_SPECIALIST",
            "expectedPointsPerMinute": 28.0,
            "preferredSiteThreatMultiplier": 1.1,
            "maxSpeedMps": 4.9,
            "defenseSusceptibility": 1.0,
            "preferredSiteIds": []
          },
          {
            "teamNumber": 9999,
            "role": "DEFENDER",
            "expectedPointsPerMinute": 5.0,
            "preferredSiteThreatMultiplier": 0.75,
            "maxSpeedMps": 4.1,
            "defenseSusceptibility": 0.6,
            "preferredSiteIds": []
          }
        ]
      }
      """;

  private final AllianceSide ourAlliance;
  private final SeasonConfig season;
  private final YaeceEngine yaece;
  private final SimSwerveSubsystem swerve;
  private final SimFuelMechanism mechanism;
  private final RebuiltFieldSimulator fieldSim;
  private final RebuiltShiftSchedule shiftSchedule;
  private final YaeceExecutionHooks hooks;
  private final YaeceDiagnostic.DiagnosticReport diagnosticReport;
  private final FieldPathfinder pathfinder;
  private final PolarAutoAlignController polarAlign;
  private final ShootOnTheMoveSolver sotmSolver;
  private final YaeceInputRecorder inputRecorder;

  private StructArrayPublisher<Pose3d> plannedPathPub = null;
  private BooleanPublisher hazardTuckPub = null;

  private boolean scoutingTracksBound = false;
  private boolean recordReplay = false;
  private double simTimeSec = 0.0;
  private int totalSelfScored = 0;
  private Optional<ShootOnTheMoveSolver.SotmSolution> latestSotm = Optional.empty();
  private Optional<PolarAutoAlignController.ChassisVelocityCommand> latestAlign = Optional.empty();
  private List<Translation2d> latestPathWaypoints = List.of();
  private boolean latestHazardAutoTuck = false;

  public RebuiltRobotContainer(
      AllianceSide ourAlliance, AllianceSide autoWinner, boolean enableNetworkTables) {
    this.ourAlliance = ourAlliance;
    this.season = SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json");
    ScoutingPriorRegistry priors = ScoutingPriorRegistry.fromJson(DEFAULT_SCOUTING_JSON);
    this.yaece =
        YaeceEngine.builder(season)
            .withAlliance(ourAlliance)
            .withKinematics(RobotKinematicsSpec.FRC_SWERVE_DEFAULT)
            .withScoutingPriors(priors)
            .build();

    if (enableNetworkTables) {
      yaece.enableNetworkTablesConsole();
      yaece.enableAdvantageScopeTelemetry(TelemetryVerbosity.FULL_ADVANTAGESCOPE);
      NetworkTable telemetry = NetworkTableInstance.getDefault().getTable("yaece/telemetry");
      this.plannedPathPub = telemetry.getStructArrayTopic("plannedPath", Pose3d.struct).publish();
      this.hazardTuckPub = telemetry.getBooleanTopic("hazardAutoTuckActive").publish();
    }

    Pose2d startPose =
        ourAlliance == AllianceSide.BLUE
            ? new Pose2d(2.2, 4.0, new Rotation2d())
            : new Pose2d(14.3, 4.0, Rotation2d.fromRadians(Math.PI));

    this.swerve = new SimSwerveSubsystem(startPose);
    this.mechanism = new SimFuelMechanism(12, 3);
    this.fieldSim = new RebuiltFieldSimulator(season);
    this.shiftSchedule = new RebuiltShiftSchedule(ourAlliance, autoWinner);

    this.hooks =
        YamsSwerveHooks.create(
            swerve::driveToPose,
            rec -> swerve.driveToPose(rec.targetPose3d().toPose2d()),
            rec -> swerve.driveToPose(rec.targetPose3d().toPose2d()),
            mechanism::stowCommand);

    // Phase 6: boot diagnostic + A* visibility-graph pathfinder around Hubs, Towers & Trench
    // Pillars
    this.diagnosticReport = YaeceDiagnostic.generateReport(season, yaece, hooks);
    this.pathfinder =
        new FieldPathfinder(season, RobotKinematicsSpec.FRC_SWERVE_DEFAULT.bumperRadiusMeters());

    // Phase 7: polar auto-align, exponential-drag SOTM solver, and deterministic replay recorder
    this.polarAlign = new PolarAutoAlignController();
    this.sotmSolver =
        new ShootOnTheMoveSolver(ShootOnTheMoveSolver.Config.REBUILT_DEFAULT, d -> 0.15 + 0.18 * d);
    this.inputRecorder = new YaeceInputRecorder();
  }

  public void setRecordReplay(boolean enabled) {
    this.recordReplay = enabled;
  }

  public Command createAutonomousEncounterCommand(BooleanSupplier driverOverride) {
    return YaeceCommandFactory.runAutonomousEncounter(yaece, hooks, driverOverride);
  }

  public Command togglePlayModeCommand() {
    return Command.noRequirements(co -> yaece.togglePlayMode()).named("YAECE Toggle PlayMode");
  }

  public Command toggleObjectiveCommand() {
    return Command.noRequirements(co -> yaece.toggleOptimizationObjective())
        .named("YAECE Toggle Objective");
  }

  public Command setDefenseStrategyCommand(DefenseStrategyMode mode) {
    return Command.noRequirements(co -> yaece.setDefenseStrategyMode(mode))
        .named("YAECE Set Defense Strategy");
  }

  public TacticalRecommendation stepPeriodic(double dtSec) {
    simTimeSec += dtSec;
    mechanism.tickCooldown(dtSec);

    RebuiltShiftSchedule.ShiftState shift = shiftSchedule.evaluate(simTimeSec);

    // 1. Feed sensor-agnostic Pose3d observations into YAECE
    List<GamePieceObservation6DoF> pieces = fieldSim.observeGamePieces(simTimeSec);
    List<RobotObservation> robots = fieldSim.observeOtherRobots(simTimeSec, simTimeSec);
    yaece.updateEgoPose(swerve.getPose3d(), simTimeSec);
    yaece.feedGamePieces(pieces);
    yaece.feedRobots(robots);

    // 2. Push dynamic 2026 REBUILT Active/Inactive HUB shift state
    yaece.setDynamicKeyActive("hub_active", shift.ourHubActive());
    yaece.setDynamicKeyTimeRemaining("hub_active", shift.secondsRemainingInWindow());

    // 3. Evaluate YAECE tactical arbiter
    var inventory = mechanism.toInventoryState();
    TacticalRecommendation rec =
        yaece.updateAndEvaluate(
            simTimeSec, inventory, shift.period(), shift.matchTimeRemainingSec());

    // Phase 8: bind scouted team priors to opponent tracks on first appearance
    if (!scoutingTracksBound) {
      List<TrackedRobot> opponents = yaece.getWorldSnapshot().opponents();
      if (!opponents.isEmpty()) {
        int[] scoutedTeams = {254, 1678, 9999};
        for (int i = 0; i < opponents.size() && i < scoutedTeams.length; i++) {
          yaece.bindOpponentTrackToTeam(opponents.get(i).trackId(), scoutedTeams[i]);
        }
        scoutingTracksBound = true;
      }
    }

    // 4. Phase 6: obstacle-aware A* pathfinding around Hubs, Towers & Trench Pillars
    Pose2d driveWaypoint = rec.targetPose3d().toPose2d();
    if (rec.intent() != EncounterIntent.IDLE) {
      FieldPathfinder.PathResult path =
          pathfinder.findPath(
              swerve.getPose2d().getTranslation(),
              rec.targetPose3d().toPose2d().getTranslation(),
              ourAlliance,
              shift.period(),
              shift.matchTimeRemainingSec());
      latestPathWaypoints = path.waypoints();
      driveWaypoint = new Pose2d(path.nextWaypoint(), rec.targetPose3d().toPose2d().getRotation());
    } else {
      latestPathWaypoints = List.of();
    }

    // Phase 6: HazardAutoTuck when approaching Trench overhead bars or Bumps
    latestHazardAutoTuck =
        HazardAutoTuck.shouldAutoStow(
            swerve.getPose2d().getTranslation(),
            swerve.getVxFieldMps(),
            swerve.getVyFieldMps(),
            season,
            ourAlliance,
            shift.period(),
            shift.matchTimeRemainingSec(),
            1.1);

    // 5. Phase 7: compute SOTM lead + PolarAutoAlignController telemetry
    OptionalDouble omegaOverride = OptionalDouble.empty();
    if (rec.intent() == EncounterIntent.SCORE) {
      ShootOnTheMoveSolver.SotmSolution sol =
          sotmSolver.solve(
              swerve.getPose2d(),
              swerve.getVxFieldMps(),
              swerve.getVyFieldMps(),
              swerve.getOmegaRadPerSec(),
              rec.targetPose3d().getTranslation());
      latestSotm = Optional.of(sol);
      omegaOverride = OptionalDouble.of(sol.aimOmegaFfRadPerSec());
    } else {
      latestSotm = Optional.empty();
    }

    if (rec.intent() != EncounterIntent.IDLE) {
      double cgExtension = (mechanism.isStowed() || latestHazardAutoTuck) ? 0.0 : 0.25;
      latestAlign =
          Optional.of(
              polarAlign.calculate(
                  swerve.getPose2d(), driveWaypoint, simTimeSec, cgExtension, omegaOverride));
    } else {
      latestAlign = Optional.empty();
    }

    // 6. Execute chassis (following obstacle-free path waypoint) & mechanism response
    if (rec.stowMechanisms()) {
      mechanism.stow();
    } else {
      mechanism.deployForOffense();
    }

    if (rec.intent() != EncounterIntent.IDLE) {
      swerve.setTargetPose(driveWaypoint);
    }
    swerve.step(dtSec);

    // Publish live A* planned path & trench tuck state to AdvantageScope NT4 if enabled
    if (plannedPathPub != null) {
      Pose3d[] pathPoses = new Pose3d[latestPathWaypoints.size()];
      for (int i = 0; i < latestPathWaypoints.size(); i++) {
        Translation2d wp = latestPathWaypoints.get(i);
        pathPoses[i] = new Pose3d(new Translation3d(wp.getX(), wp.getY(), 0.05), new Rotation3d());
      }
      plannedPathPub.set(pathPoses);
    }
    if (hazardTuckPub != null) {
      hazardTuckPub.set(latestHazardAutoTuck);
    }

    // 7. Simulate physical intake / shooting interactions & record self-scores in ledger
    if (rec.intent() == EncounterIntent.GATHER
        && mechanism.canIntakeMore()
        && fieldSim.tryConsumeNearestFuel(swerve.getPose2d().getTranslation())) {
      mechanism.tryIntakeOne();
    } else if (rec.intent() == EncounterIntent.SCORE
        && shift.ourHubActive()
        && swerve.isAtPose(rec.targetPose3d().toPose2d())
        && mechanism.tryShootOne()) {
      yaece.recordSelfScored(rec.targetId(), "fuel", shift.period(), simTimeSec);
      totalSelfScored++;
    }

    // Phase 7: optionally capture tick for bit-identical offline JSONL replay
    if (recordReplay) {
      inputRecorder.record(
          new RecordedTick(
              simTimeSec,
              shift.matchTimeRemainingSec(),
              shift.period(),
              swerve.getPose3d(),
              pieces,
              robots,
              inventory.heldCountsByPieceId(),
              PlayMode.OFFENSE,
              DefenseStrategyMode.AUTO_ADAPTIVE,
              OptimizationObjective.RANKING_POINTS,
              Map.of("hub_active", shift.ourHubActive())));
    }

    return rec;
  }

  public SeasonConfig getSeason() {
    return season;
  }

  public YaeceEngine getYaece() {
    return yaece;
  }

  public SimSwerveSubsystem getSwerve() {
    return swerve;
  }

  public SimFuelMechanism getMechanism() {
    return mechanism;
  }

  public RebuiltShiftSchedule getShiftSchedule() {
    return shiftSchedule;
  }

  public YaeceDiagnostic.DiagnosticReport getDiagnosticReport() {
    return diagnosticReport;
  }

  public Optional<ShootOnTheMoveSolver.SotmSolution> getLatestSotmSolution() {
    return latestSotm;
  }

  public Optional<PolarAutoAlignController.ChassisVelocityCommand> getLatestAlignCommand() {
    return latestAlign;
  }

  public List<Translation2d> getLatestPathWaypoints() {
    return latestPathWaypoints;
  }

  public boolean isHazardAutoTuckActive() {
    return latestHazardAutoTuck;
  }

  public YaeceInputRecorder getInputRecorder() {
    return inputRecorder;
  }

  public double getSimTimeSec() {
    return simTimeSec;
  }

  public int getTotalSelfScored() {
    return totalSelfScored;
  }
}
