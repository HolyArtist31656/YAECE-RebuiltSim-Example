// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import frc.robot.sim.RebuiltFieldSimulator;
import frc.robot.sim.RebuiltShiftSchedule;
import frc.robot.subsystems.SimFuelMechanism;
import frc.robot.subsystems.SimSwerveSubsystem;
import java.util.ArrayList;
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
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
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
import yaece.season.StaticObstacleSpec;
import yaece.tactics.EncounterIntent;
import yaece.tactics.HazardAutoTuck;
import yaece.tactics.PolarAutoAlignController;
import yaece.tactics.RobotKinematicsSpec;
import yaece.tactics.ShootOnTheMoveSolver;
import yaece.tactics.TacticalRecommendation;
import yaece.tactics.YaeceDiagnostic;
import yaece.tactics.YaeceEngine;
import yaece.world.TrackedRobot;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.NavGrid;
import yapl.core.safety.AttcCbfSafetyFilter;

/**
 * Full-stack WPILib 2027 robot container modeled on 6328 Darwin (150 lb, 4.2 m/s, 40-FUEL hopper,
 * 8-FUEL Auto preload, active Shoot-on-the-Move, Neutral-to-Alliance shuttling during inactive
 * shifts, conserved Hub chute returns, 6-robot rigid-body presence, anti-ping-pong defender bypass,
 * and calibrated 4-component AdvantageScope poses for {@code Robot_Darwin/config.json}).
 */
public final class RebuiltRobotContainer {
  private static final double SOTM_MIN_RANGE_M = 1.15;
  private static final double SOTM_MAX_RANGE_M = 3.6;
  private static final double REPLAN_INTERVAL_SEC = 0.25;
  private static final double BLOCKED_CORRIDOR_RADIUS_M = 1.15;
  private static final double WAYPOINT_HANDOFF_RADIUS_M = 0.55;
  private static final double BYPASS_COMMIT_SEC = 0.65;
  private static final double PROGRESS_CHECK_INTERVAL_SEC = 0.90;
  private static final double MIN_PROGRESS_METERS = 0.35;
  private static final Translation2d BLUE_HUB = new Translation2d(4.62, 4.03);
  private static final Translation2d RED_HUB = new Translation2d(11.92, 4.03);

  private static final String DEFAULT_SCOUTING_JSON =
      """
      {
        "teams": [
          {
            "teamNumber": 254,
            "role": "PRIMARY_SCORER",
            "expectedPointsPerMinute": 42.0,
            "preferredSiteThreatMultiplier": 1.25,
            "maxSpeedMps": 4.8,
            "defenseSusceptibility": 1.2,
            "preferredSiteIds": ["alliance_hub_close", "alliance_hub_far_south"]
          },
          {
            "teamNumber": 1678,
            "role": "ENDGAME_SPECIALIST",
            "expectedPointsPerMinute": 28.0,
            "preferredSiteThreatMultiplier": 1.1,
            "maxSpeedMps": 4.5,
            "defenseSusceptibility": 1.0,
            "preferredSiteIds": []
          },
          {
            "teamNumber": 9999,
            "role": "DEFENDER",
            "expectedPointsPerMinute": 5.0,
            "preferredSiteThreatMultiplier": 0.75,
            "maxSpeedMps": 4.3,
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
  private final NavGrid yaplNavGrid;
  private final BitSetThetaStarPathfinder yaplPathfinder;
  private final AttcCbfSafetyFilter attcCbfFilter;
  private final PolarAutoAlignController polarAlign;
  private final ShootOnTheMoveSolver sotmSolver;
  private final YaeceInputRecorder inputRecorder;

  private StructArrayPublisher<Pose3d> plannedPathPub = null;
  private StructArrayPublisher<Pose3d> darwinComponentsPub = null;
  private BooleanPublisher hazardTuckPub = null;
  private DoublePublisher observedAlliancePub = null;
  private DoublePublisher opponentObservedPub = null;

  private boolean scoutingTracksBound = false;
  private boolean recordReplay = false;
  private double simTimeSec = 0.0;
  private double lastReplanSec = -10.0;
  private int totalSelfScored = 0;
  private int sotmShotsFired = 0;
  private int alternatePathReplans = 0;
  private int lastPushedAllianceScore = -1;
  private int lastPushedOpponentScore = -1;
  private boolean autoSyncObservedScores = true;

  private enum CycleState {
    GATHERING,
    SCORING,
    SHUTTLING,
    DEFENDING
  }

  // Schmitt-trigger cycle state machine + locked targets (eliminates indecisive oscillation)
  private CycleState cycleState = CycleState.SCORING;
  private Translation2d lockedFuelTarget = null;
  private Translation2d lockedShootPose = null;

  // Anti-ping-pong corridor hysteresis & progress watchdog
  private int committedBypassSide = 0; // -1 = South, 0 = none, +1 = North
  private double bypassLockUntilSec = -10.0;
  private double lastProgressCheckSec = 0.0;
  private Translation2d lastProgressPos;
  private int autoPass =
      0; // 0=preload dump, 1=pass1 gather, 2=pass1 dump, 3=pass2 gather, 4=pass2 dump
  private double darwinIntakeDeployRad = 0.0;
  private double darwinHoodDeltaRad = 0.0;
  private double darwinIntakeAngleRad = Math.toRadians(147.5); // 147.5 deg stowed -> 0 deg deployed
  private double darwinTrashCompactorZ = 0.554692;
  private double fuelLockExpireSec = 0.0;
  private Translation2d ignoredFuelPos = null;
  private double ignoreFuelUntilSec = -10.0;
  private Translation2d escapeTarget = null;
  private double escapeUntilSec = -10.0;

  private Optional<ShootOnTheMoveSolver.SotmSolution> latestSotm = Optional.empty();
  private Optional<PolarAutoAlignController.ChassisVelocityCommand> latestAlign = Optional.empty();
  private List<Translation2d> latestPathWaypoints = List.of();
  private int activeWaypointIdx = 1;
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
      NetworkTable console = NetworkTableInstance.getDefault().getTable("yaece/console");
      this.observedAlliancePub = console.getDoubleTopic("observedAllianceScore").publish();
      this.opponentObservedPub = console.getDoubleTopic("opponentObservedScore").publish();
      NetworkTable yacSimTable = NetworkTableInstance.getDefault().getTable("YACSim");
      this.darwinComponentsPub =
          yacSimTable.getStructArrayTopic("DarwinComponentPoses", Pose3d.struct).publish();
    }

    Pose2d startPose =
        ourAlliance == AllianceSide.BLUE
            ? new Pose2d(2.2, 4.0, new Rotation2d())
            : new Pose2d(14.3, 4.0, Rotation2d.fromRadians(Math.PI));

    this.swerve = new SimSwerveSubsystem(startPose);
    this.lastProgressPos = startPose.getTranslation();
    this.mechanism =
        new SimFuelMechanism(
            SimFuelMechanism.DARWIN_HOPPER_CAPACITY, SimFuelMechanism.DARWIN_AUTO_PRELOAD);
    this.fieldSim = new RebuiltFieldSimulator(season);
    this.shiftSchedule = new RebuiltShiftSchedule(ourAlliance, autoWinner);

    this.hooks =
        YamsSwerveHooks.create(
            swerve::driveToPose,
            rec -> swerve.driveToPose(rec.targetPose3d().toPose2d()),
            rec -> swerve.driveToPose(rec.targetPose3d().toPose2d()),
            mechanism::stowCommand);

    this.diagnosticReport = YaeceDiagnostic.generateReport(season, yaece, hooks);
    this.yaplNavGrid = buildStaticNavGrid(season);
    this.yaplPathfinder = new BitSetThetaStarPathfinder(yaplNavGrid);
    this.attcCbfFilter =
        new AttcCbfSafetyFilter(1.10, 0.20, SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS);
    this.polarAlign = new PolarAutoAlignController();
    this.sotmSolver =
        new ShootOnTheMoveSolver(ShootOnTheMoveSolver.Config.REBUILT_DEFAULT, d -> 0.14 + 0.16 * d);
    this.inputRecorder = new YaeceInputRecorder();
  }

  private static NavGrid buildStaticNavGrid(SeasonConfig season) {
    NavGrid grid = new NavGrid(16.54, 8.21, 0.25);
    for (StaticObstacleSpec obs : season.staticObstacles()) {
      if (!obs.blocksChassis()) {
        continue;
      }
      List<Translation2d> poly = season.resolvedObstaclePolygon(obs, AllianceSide.BLUE);
      double minX = Double.POSITIVE_INFINITY;
      double maxX = Double.NEGATIVE_INFINITY;
      double minY = Double.POSITIVE_INFINITY;
      double maxY = Double.NEGATIVE_INFINITY;
      for (Translation2d v : poly) {
        minX = Math.min(minX, v.getX());
        maxX = Math.max(maxX, v.getX());
        minY = Math.min(minY, v.getY());
        maxY = Math.max(maxY, v.getY());
      }
      grid.addStaticRect(minX, minY, maxX, maxY, 0.36);
    }
    // Seal narrow pockets behind Blue & Red Towers to the Alliance walls so Theta* never wedges
    // there
    grid.addStaticRect(0.0, 3.05, 1.15, 5.05, 0.32);
    grid.addStaticRect(15.39, 3.05, 16.54, 5.05, 0.32);
    return grid;
  }

  public void setAutoSyncObservedScores(boolean enabled) {
    this.autoSyncObservedScores = enabled;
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
    boolean blueHubActive =
        ourAlliance == AllianceSide.BLUE ? shift.ourHubActive() : !shift.ourHubActive();
    boolean redHubActive =
        ourAlliance == AllianceSide.RED ? shift.ourHubActive() : !shift.ourHubActive();
    if (simTimeSec <= 25.0 || simTimeSec >= 130.0) {
      blueHubActive = true;
      redHubActive = true;
    }

    // 1. Step fast game-playing allies & opponents, Hub returns, and Outpost drops
    fieldSim.stepAgents(
        dtSec, simTimeSec, swerve.getPose2d().getTranslation(), blueHubActive, redHubActive);
    List<GamePieceObservation6DoF> pieces = fieldSim.observeGamePieces(simTimeSec);
    List<RobotObservation> robots = fieldSim.observeOtherRobots(simTimeSec, simTimeSec);
    yaece.updateEgoPose(swerve.getPose3d(), simTimeSec);
    yaece.feedGamePieces(pieces);
    yaece.feedRobots(robots);

    // 2. Push dynamic Hub shift state AND live observed alliance/opponent scores (never -1)
    yaece.setDynamicKeyActive("hub_active", shift.ourHubActive());
    yaece.setDynamicKeyTimeRemaining("hub_active", shift.secondsRemainingInWindow());
    int liveAllianceScore = totalSelfScored + fieldSim.getAllyScoredPoints();
    int liveOpponentScore = fieldSim.getOpponentScoredPoints();
    if (autoSyncObservedScores
        && liveAllianceScore != lastPushedAllianceScore
        && liveAllianceScore >= yaece.getLedger().getEstimatedAllianceScore()) {
      yaece.getLedger().updateObservedAllianceScore(liveAllianceScore, simTimeSec);
      lastPushedAllianceScore = liveAllianceScore;
    }
    if (autoSyncObservedScores
        && liveOpponentScore != lastPushedOpponentScore
        && liveOpponentScore > 0) {
      yaece.getLedger().updateOpponentObservedScore(liveOpponentScore, simTimeSec);
      lastPushedOpponentScore = liveOpponentScore;
    }
    if (observedAlliancePub != null) {
      observedAlliancePub.set(liveAllianceScore);
    }
    if (opponentObservedPub != null) {
      opponentObservedPub.set(liveOpponentScore);
    }

    // 3. Evaluate YAECE tactical arbiter
    var inventory = mechanism.toInventoryState();
    TacticalRecommendation rec =
        yaece.updateAndEvaluate(
            simTimeSec, inventory, shift.period(), shift.matchTimeRemainingSec());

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

    // 4. Determine continuous drive goal (Auto sweep, Alliance shuttle pile, Neutral Zone, Defense)
    Translation2d ourHub = ourAlliance == AllianceSide.BLUE ? BLUE_HUB : RED_HUB;
    Translation2d egoPos = swerve.getPose2d().getTranslation();
    Translation2d rawGoal = resolveContinuousGoal(rec, shift, egoPos);
    Translation2d goalPos =
        fieldSim.resolveStaticCollisions(rawGoal, RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.14);

    // 5. Anti-ping-pong progress watchdog + YAPL NavGrid Theta* alternate-path replanning
    List<Translation2d> oppPositions = fieldSim.getAllOtherRobotPositions();
    if ((simTimeSec - lastProgressCheckSec) >= PROGRESS_CHECK_INTERVAL_SEC) {
      double moved = egoPos.getDistance(lastProgressPos);
      if (moved < MIN_PROGRESS_METERS
          && egoPos.getDistance(goalPos) > 0.70
          && rec.intent() != EncounterIntent.HOLD_STAGE
          && !canShootOnTheMoveNow(rec, shift, egoPos, ourHub)) {
        committedBypassSide = committedBypassSide >= 0 ? -1 : 1;
        bypassLockUntilSec = simTimeSec + BYPASS_COMMIT_SEC;
        // Force a 0.75 s escape toward open midfield or Alliance center to break any Trench/wall
        // wedge
        double escX =
            egoPos.getX() > 5.0 ? 8.27 : (ourAlliance == AllianceSide.BLUE ? 2.65 : 13.89);
        double escY = egoPos.getY() >= 4.03 ? 5.60 : 2.60;
        escapeTarget = new Translation2d(escX, escY);
        escapeUntilSec = simTimeSec + 0.75;
        lockedFuelTarget = null;
        lastReplanSec = -10.0;
        alternatePathReplans++;
      }
      lastProgressPos = egoPos;
      lastProgressCheckSec = simTimeSec;
    }
    if (escapeTarget != null && simTimeSec < escapeUntilSec) {
      goalPos =
          fieldSim.resolveStaticCollisions(
              escapeTarget, RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.14);
    }

    Translation2d blockingOpp = findBlockingOpponent(egoPos, oppPositions);
    boolean pathBlocked = blockingOpp != null;
    boolean bypassLocked = simTimeSec < bypassLockUntilSec;
    boolean needsReplan =
        latestPathWaypoints.size() < 2
            || activeWaypointIdx >= latestPathWaypoints.size()
            || (pathBlocked && (simTimeSec - lastReplanSec) >= REPLAN_INTERVAL_SEC)
            || latestPathWaypoints.get(latestPathWaypoints.size() - 1).getDistance(goalPos) > 0.85;

    if (needsReplan) {
      Translation2d safeStart =
          fieldSim.resolveStaticCollisions(egoPos, RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.14);
      yaplNavGrid.clearDynamicObstacles();
      for (Translation2d opp : oppPositions) {
        if (opp.getDistance(safeStart) > 0.90 && opp.getDistance(goalPos) > 0.90) {
          yaplNavGrid.addDynamicCircle(opp, 0.58);
        }
      }

      if (pathBlocked && !bypassLocked) {
        // Choose clearer lateral side around defender and commit for BYPASS_COMMIT_SEC
        double northClearance = 7.40 - blockingOpp.getY();
        double southClearance = blockingOpp.getY() - 0.80;
        if (committedBypassSide == 0) {
          committedBypassSide = northClearance >= southClearance ? 1 : -1;
        } else if ((committedBypassSide > 0 && northClearance < 1.1)
            || (committedBypassSide < 0 && southClearance < 1.1)) {
          committedBypassSide = -committedBypassSide;
        }
        bypassLockUntilSec = simTimeSec + BYPASS_COMMIT_SEC;
        alternatePathReplans++;
      }

      List<Translation2d> planned = planObstacleSafePath(safeStart, goalPos, blockingOpp);
      latestPathWaypoints = planned;
      activeWaypointIdx = Math.min(1, Math.max(0, planned.size() - 1));
      lastReplanSec = simTimeSec;
    }

    // Advance smooth handoff waypoint without stopping
    while (activeWaypointIdx < latestPathWaypoints.size() - 1
        && egoPos.getDistance(latestPathWaypoints.get(activeWaypointIdx))
            < WAYPOINT_HANDOFF_RADIUS_M) {
      activeWaypointIdx++;
    }
    Translation2d activeTarget =
        activeWaypointIdx < latestPathWaypoints.size() - 1
            ? latestPathWaypoints.get(activeWaypointIdx)
            : goalPos;

    // 6. HazardAutoTuck + Active Shoot-on-the-Move (SOTM)
    latestHazardAutoTuck =
        HazardAutoTuck.shouldAutoStow(
            egoPos,
            swerve.getVxFieldMps(),
            swerve.getVyFieldMps(),
            season,
            ourAlliance,
            shift.period(),
            shift.matchTimeRemainingSec(),
            1.1);

    if (rec.stowMechanisms()) {
      mechanism.stow();
    } else {
      mechanism.deployForOffense();
    }

    boolean inAllianceShootZone =
        ourAlliance == AllianceSide.BLUE ? egoPos.getX() <= 4.0 : egoPos.getX() >= 12.54;
    boolean canShootOnTheMove =
        !rec.stowMechanisms()
            && rec.intent() != EncounterIntent.DEFEND_INTERCEPT
            && shift.ourHubActive()
            && mechanism.getHeldFuelCount() > 0
            && !latestHazardAutoTuck
            && inAllianceShootZone
            && egoPos.getDistance(ourHub) >= SOTM_MIN_RANGE_M
            && egoPos.getDistance(ourHub) <= SOTM_MAX_RANGE_M;

    OptionalDouble omegaOverride = OptionalDouble.empty();
    Translation2d headingTarget =
        (cycleState == CycleState.GATHERING
                && lockedFuelTarget != null
                && egoPos.getDistance(lockedFuelTarget) <= 2.2)
            ? lockedFuelTarget
            : activeTarget;
    double desiredHeadingRad =
        Math.atan2(headingTarget.getY() - egoPos.getY(), headingTarget.getX() - egoPos.getX());
    if (canShootOnTheMove || rec.intent() == EncounterIntent.SCORE) {
      ShootOnTheMoveSolver.SotmSolution sol =
          sotmSolver.solve(
              swerve.getPose2d(),
              swerve.getVxFieldMps(),
              swerve.getVyFieldMps(),
              swerve.getOmegaRadPerSec(),
              new Translation3d(ourHub.getX(), ourHub.getY(), 1.83));
      latestSotm = Optional.of(sol);
      omegaOverride = OptionalDouble.of(sol.aimOmegaFfRadPerSec());
      desiredHeadingRad = Math.atan2(ourHub.getY() - egoPos.getY(), ourHub.getX() - egoPos.getX());
    } else {
      latestSotm = Optional.empty();
    }

    // 7. Continuous velocity command + YAPL AttcCbfSafetyFilter + 6-robot rigid-body resolution
    double dx = activeTarget.getX() - egoPos.getX();
    double dy = activeTarget.getY() - egoPos.getY();
    double distToWp = Math.hypot(dx, dy);
    double desiredSpeed =
        distToWp > 0.10
            ? Math.min(SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS, Math.max(1.8, distToWp * 3.8))
            : 0.0;
    double vxCmd = distToWp > 1e-4 ? (dx / distToWp) * desiredSpeed : 0.0;
    double vyCmd = distToWp > 1e-4 ? (dy / distToWp) * desiredSpeed : 0.0;
    double headingErr =
        wrapRadians(desiredHeadingRad - swerve.getPose2d().getRotation().getRadians());
    double omegaCmd =
        omegaOverride.isPresent()
            ? headingErr * 5.0 + omegaOverride.getAsDouble()
            : headingErr * 4.5;

    List<AttcCbfSafetyFilter.AdversarialObstacle> cbfObstacles =
        new ArrayList<>(oppPositions.size());
    for (Translation2d opp : oppPositions) {
      cbfObstacles.add(new AttcCbfSafetyFilter.AdversarialObstacle(opp, 0.0, 0.0, 0.42, 1.4, 0.04));
    }
    ChassisVelocities safeVel =
        attcCbfFilter.filter(egoPos, new ChassisVelocities(vxCmd, vyCmd, omegaCmd), cbfObstacles);
    swerve.stepVelocity(safeVel.vx, safeVel.vy, safeVel.omega, dtSec);

    // 8a. Directional multi-ball front roller intake BEFORE bumper-kick physics!
    // Auto-retract intake if another robot is within 1.35 m in front of Darwin (prevents clipping)
    boolean robotBlockingFrontIntake = isAnotherRobotInFrontOfIntake(swerve.getPose2d());
    boolean intakeDeployed =
        !rec.stowMechanisms()
            && !latestHazardAutoTuck
            && !robotBlockingFrontIntake
            && cycleState == CycleState.GATHERING
            && mechanism.canIntakeMore();
    if (intakeDeployed) {
      int room = mechanism.getMaxCapacity() - mechanism.getHeldFuelCount();
      int grabbed = fieldSim.consumeFuelInFrontRoller(swerve.getPose2d(), Math.min(3, room));
      for (int i = 0; i < grabbed; i++) {
        mechanism.tryIntakeOne();
      }
    }

    // Enforce hard 6-robot rigid-body separation, static-obstacle push-out, and 3D FUEL physics
    Translation2d resolvedEgo =
        fieldSim.resolveAllRobotCollisions(
            swerve.getPose2d().getTranslation(),
            swerve.getPose2d().getRotation().getRadians(),
            intakeDeployed,
            swerve.getVxFieldMps(),
            swerve.getVyFieldMps(),
            dtSec);
    if (cycleState == CycleState.DEFENDING && simTimeSec >= 125.0) {
      double g420X =
          ourAlliance == AllianceSide.BLUE
              ? Math.min(14.0, resolvedEgo.getX())
              : Math.max(2.5, resolvedEgo.getX());
      resolvedEgo = new Translation2d(g420X, resolvedEgo.getY());
    }
    double liveIntakeExtM =
        0.30 * Math.max(0.0, 1.0 - darwinIntakeAngleRad / Math.toRadians(147.5));
    swerve.setPosition(resolvedEgo, liveIntakeExtM);

    Pose2d driveWaypoint = new Pose2d(activeTarget, Rotation2d.fromRadians(desiredHeadingRad));
    double cgExtension = (mechanism.isStowed() || latestHazardAutoTuck) ? 0.0 : 0.25;
    latestAlign =
        Optional.of(
            polarAlign.calculate(
                swerve.getPose2d(), driveWaypoint, simTimeSec, cgExtension, omegaOverride));

    // Publish live YAPL Theta* path and trench tuck state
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

    // 8b. Active SOTM firing + Neutral-to-Alliance shuttling
    Pose2d postPose = swerve.getPose2d();
    Translation2d postPos = postPose.getTranslation();

    boolean canShuttleNow =
        !shift.ourHubActive()
            && shift.secondsRemainingInWindow() > 6.5
            && !rec.stowMechanisms()
            && rec.intent() != EncounterIntent.DEFEND_INTERCEPT
            && rec.intent() != EncounterIntent.DEFEND_PIN_RETREAT
            && !latestHazardAutoTuck
            && mechanism.getHeldFuelCount() > 0
            && postPos.getX() >= 5.2
            && postPos.getX() <= 11.3;

    boolean firedOrShuttled = false;
    if (canShootOnTheMove && mechanism.tryShootOne()) {
      String siteId =
          (rec.intent() == EncounterIntent.SCORE
                  && rec.targetId() != null
                  && !rec.targetId().isBlank())
              ? rec.targetId()
              : "alliance_hub_close";
      yaece.recordSelfScored(siteId, "fuel", shift.period(), simTimeSec);
      totalSelfScored++;
      fieldSim.enqueueHubReturn(ourAlliance == AllianceSide.BLUE, simTimeSec);
      if (Math.hypot(swerve.getVxFieldMps(), swerve.getVyFieldMps()) > 0.5) {
        sotmShotsFired++;
      }
      firedOrShuttled = true;
    } else if (canShuttleNow && mechanism.tryShootOne()) {
      // Early/mid inactive shift: shuttle Neutral Zone FUEL back to Alliance Zone;
      // final 6.5 s of inactive shift stops shuttling to pre-fill Darwin's hopper!
      fieldSim.shuttleFuelToAllianceZone(postPos, ourAlliance == AllianceSide.BLUE, 1);
      firedOrShuttled = true;
    }

    publishDarwinComponentPoses(
        dtSec, intakeDeployed, canShootOnTheMove || canShuttleNow || firedOrShuttled);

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

  /**
   * Publishes the exact 4-component {@code Pose3d[]} calibrated to 6328's {@code
   * Robot_Darwin/config.json} so Darwin's hood, slapdown intake, hopper bar, and top shooter render
   * cleanly without inheriting the 10-element built-in rig swerve offsets.
   */
  /**
   * Publishes 6328 Mechanical Advantage's exact 4-component Darwin linkage poses from {@code
   * DarwinMechanism3d.java}: {@code [hoodPose, intakePose, frontHopperPose, trashCompactorPose]}.
   */
  private void publishDarwinComponentPoses(
      double dtSec, boolean intakeDeployed, boolean activelyLaunching) {
    if (darwinComponentsPub == null) {
      return;
    }
    // 6328 DarwinMechanism3d constants (exact inches -> meters)
    double robotToPivotX = 12.480 * 0.0254;
    double pivotToSlotYOffset = 2.393 * 0.0254;
    double pivotToWasherNorm = 7.204 * 0.0254;
    double slotStartToHopperX = 6.789 * 0.0254;
    double slotAngle = Math.toRadians(70.0);

    // Intake angle: 147.5 deg stowed flush -> 0 deg deployed forward; front hopper slides with
    // slot!
    double targetIntakeAngle = intakeDeployed ? 0.0 : Math.toRadians(147.5);
    darwinIntakeAngleRad += (targetIntakeAngle - darwinIntakeAngleRad) * Math.min(1.0, dtSec * 8.0);

    double pivotToWasherX = pivotToWasherNorm * Math.cos(darwinIntakeAngleRad);
    double slotToWasherY = pivotToWasherNorm * Math.sin(darwinIntakeAngleRad) - pivotToSlotYOffset;
    double washerToSlotX = slotToWasherY / Math.tan(slotAngle);
    double robotToHopperX = robotToPivotX + pivotToWasherX + washerToSlotX + slotStartToHopperX;

    // Hood pitch tracks launching state; trash compactor compresses slightly as hopper fills
    double targetHood = activelyLaunching ? 0.30 : 0.0;
    darwinHoodDeltaRad += (targetHood - darwinHoodDeltaRad) * Math.min(1.0, dtSec * 9.0);
    double fillFrac = (double) mechanism.getHeldFuelCount() / mechanism.getMaxCapacity();
    double targetCompactorZ = 0.554692 - (activelyLaunching ? 0.06 * fillFrac : 0.0);
    darwinTrashCompactorZ +=
        (targetCompactorZ - darwinTrashCompactorZ) * Math.min(1.0, dtSec * 6.0);

    Pose3d[] darwinPoses =
        new Pose3d[] {
          // Component 0: Hood
          new Pose3d(
              new Translation3d(-0.2634, 0.0, 0.4866),
              new Rotation3d(0.0, Math.toRadians(-10.0) + darwinHoodDeltaRad, 0.0)),
          // Component 1: Slapdown Intake (147.5 deg stowed -> 0 deg deployed)
          new Pose3d(
              new Translation3d(robotToPivotX, 0.0, 0.186),
              new Rotation3d(0.0, -darwinIntakeAngleRad, 0.0)),
          // Component 2: Front Hopper polycarbonate extension (slides forward cleanly via slot)
          new Pose3d(new Translation3d(robotToHopperX, 0.0, 0.37), new Rotation3d()),
          // Component 3: Trash Compactor (slides vertically along Z)
          new Pose3d(new Translation3d(0.01, 0.0, darwinTrashCompactorZ), new Rotation3d())
        };
    darwinComponentsPub.set(darwinPoses);
  }

  private List<Translation2d> planObstacleSafePath(
      Translation2d start, Translation2d goal, Translation2d blockingOpp) {
    // Plan with dynamic robot avoidance first, then compare against static-only shortest path.
    // If avoiding a defender adds > 2.8 m of detour, push straight through instead of hesitating!
    List<Translation2d> dynamicPath = yaplPathfinder.findPath(start, goal).orElse(List.of());
    yaplNavGrid.clearDynamicObstacles();
    List<Translation2d> staticOnly = yaplPathfinder.findPath(start, goal).orElse(List.of());

    if (dynamicPath.size() >= 2 && staticOnly.size() >= 2) {
      double dynLen = polylineLength(dynamicPath);
      double statLen = polylineLength(staticOnly);
      if (dynLen - statLen <= 2.8) {
        return dynamicPath;
      }
      return staticOnly;
    }
    if (dynamicPath.size() >= 2) {
      return dynamicPath;
    }
    if (staticOnly.size() >= 2) {
      return staticOnly;
    }

    // Final guaranteed Hub-free Trench corridor route
    if (fieldSim.segmentIntersectsStaticObstacle(
        start, goal, RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.05)) {
      double laneY =
          (committedBypassSide != 0 ? committedBypassSide > 0 : start.getY() >= 4.03) ? 7.55 : 0.65;
      Translation2d via1 =
          fieldSim.resolveStaticCollisions(
              new Translation2d(start.getX(), laneY), RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.12);
      Translation2d via2 =
          fieldSim.resolveStaticCollisions(
              new Translation2d(goal.getX(), laneY), RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.12);
      return List.of(start, via1, via2, goal);
    }
    return List.of(start, goal);
  }

  private Translation2d resolveContinuousGoal(
      TacticalRecommendation rec, RebuiltShiftSchedule.ShiftState shift, Translation2d egoPos) {
    boolean isBlue = ourAlliance == AllianceSide.BLUE;
    int held = mechanism.getHeldFuelCount();

    if (rec.intent() == EncounterIntent.DEFEND_INTERCEPT
        || rec.intent() == EncounterIntent.DEFEND_PIN_RETREAT) {
      cycleState = CycleState.DEFENDING;
      lockedFuelTarget = null;
      lockedShootPose = null;
      Translation2d defPt = rec.targetPose3d().toPose2d().getTranslation();
      double safeX = isBlue ? Math.min(13.2, defPt.getX()) : Math.max(3.3, defPt.getX());
      double safeY = Math.max(0.75, Math.min(7.45, defPt.getY()));
      return new Translation2d(safeX, safeY);
    }

    // Real 2-Pass 20s Autonomous: preload dump -> Pass 1 Neutral sweep & dump -> Pass 2 sweep &
    // dump
    if (simTimeSec <= 20.0) {
      if (autoPass == 0) {
        if (held == 0 || simTimeSec >= 2.6) {
          autoPass = 1;
        } else {
          cycleState = CycleState.SCORING;
          return isBlue ? new Translation2d(3.0, 4.8) : new Translation2d(13.5, 4.8);
        }
      }
      if (autoPass == 1) {
        if (held >= 18 || simTimeSec >= 7.6) {
          autoPass = 2;
          lockedFuelTarget = null;
        } else {
          cycleState = CycleState.GATHERING;
          return approachFuelWithFrontRoller(
              acquireOrHoldFuelTarget(egoPos, 5.2, 10.2, new Translation2d(7.4, 5.4)));
        }
      }
      if (autoPass == 2) {
        if (held == 0) {
          autoPass = simTimeSec < 14.5 ? 3 : 4;
        } else {
          cycleState = CycleState.SCORING;
          return isBlue ? new Translation2d(2.85, 5.20) : new Translation2d(13.69, 5.20);
        }
      }
      if (autoPass == 3) {
        if (held >= 18 || simTimeSec >= 16.0) {
          autoPass = 4;
          lockedFuelTarget = null;
        } else {
          cycleState = CycleState.GATHERING;
          return approachFuelWithFrontRoller(
              acquireOrHoldFuelTarget(egoPos, 5.2, 10.2, new Translation2d(7.6, 2.7)));
        }
      }
      cycleState = CycleState.SCORING;
      lockedFuelTarget = null;
      return isBlue ? new Translation2d(2.85, 2.90) : new Translation2d(13.69, 2.90);
    }

    // Schmitt-trigger Teleop / Endgame cycle transitions (never abort mid-volley!)
    boolean hubActive = shift.ourHubActive();
    boolean lowWindowTime =
        shift.secondsRemainingInWindow() <= 4.5 || shift.matchTimeRemainingSec() <= 4.5;
    if (cycleState == CycleState.DEFENDING) {
      cycleState = (hubActive && held >= 8) ? CycleState.SCORING : CycleState.GATHERING;
    }

    if (hubActive) {
      if (cycleState == CycleState.SCORING) {
        if (held == 0) {
          cycleState = CycleState.GATHERING;
          lockedShootPose = null;
        }
      } else {
        if (held >= 16 || (lowWindowTime && held >= 8)) {
          cycleState = CycleState.SCORING;
          lockedFuelTarget = null;
          double shootX = isBlue ? 2.75 : 13.79;
          double shootY = egoPos.getY() >= 4.03 ? 5.30 : 2.75;
          lockedShootPose = new Translation2d(shootX, shootY);
        }
      }
    } else {
      // Hub inactive: shuttle early/mid shift, then pre-fill hopper in final 6.5 s!
      lockedShootPose = null;
      boolean preLoadWindow = shift.secondsRemainingInWindow() <= 6.5;
      if (preLoadWindow) {
        cycleState = held >= 24 ? CycleState.SCORING : CycleState.GATHERING;
      } else if (cycleState == CycleState.SCORING) {
        cycleState = held >= 12 ? CycleState.SHUTTLING : CycleState.GATHERING;
      } else if (cycleState == CycleState.SHUTTLING && held <= 2) {
        cycleState = CycleState.GATHERING;
      } else if (cycleState == CycleState.GATHERING && held >= 16) {
        cycleState = CycleState.SHUTTLING;
        lockedFuelTarget = null;
      }
    }

    if (cycleState == CycleState.SCORING) {
      if (lockedShootPose == null) {
        double shootX = isBlue ? 2.75 : 13.79;
        double shootY = egoPos.getY() >= 4.03 ? 5.30 : 2.75;
        lockedShootPose = new Translation2d(shootX, shootY);
      }
      return lockedShootPose;
    }

    if (cycleState == CycleState.SHUTTLING) {
      double shuttleX = isBlue ? 6.10 : 10.44;
      double shuttleY = egoPos.getY() >= 4.03 ? 5.60 : 2.50;
      return new Translation2d(shuttleX, shuttleY);
    }

    // GATHERING: prioritize open non-corner Alliance Zone FUEL when Hub active, else sweep Neutral
    // Zone
    if (hubActive) {
      double minX = isBlue ? 0.05 : 12.44;
      double maxX = isBlue ? 4.10 : 16.49;
      Translation2d allianceTarget = acquireOrHoldFuelTarget(egoPos, minX, maxX, null);
      if (allianceTarget != null
          && allianceTarget.getY() >= 0.55
          && allianceTarget.getY() <= 7.65) {
        return approachFuelWithFrontRoller(allianceTarget);
      }
    }
    return approachFuelWithFrontRoller(
        acquireOrHoldFuelTarget(
            egoPos,
            isBlue ? 5.2 : 6.3,
            isBlue ? 10.2 : 11.3,
            isBlue ? new Translation2d(7.5, 5.2) : new Translation2d(9.0, 5.2)));
  }

  /**
   * Offsets wall-hugging FUEL targets 0.48 m inward from perimeter walls so Darwin's center stays
   * clear of the wall while its extended front roller (+0.30..+0.74 m) sweeps the wall clean.
   */
  private Translation2d approachFuelWithFrontRoller(Translation2d fuelPt) {
    if (fuelPt == null) {
      return new Translation2d(7.5, 4.0);
    }
    double ax = Math.max(0.56, Math.min(15.98, fuelPt.getX()));
    double ay = Math.max(0.56, Math.min(7.65, fuelPt.getY()));
    return new Translation2d(ax, ay);
  }

  private Translation2d acquireOrHoldFuelTarget(
      Translation2d egoPos, double minX, double maxX, Translation2d fallback) {
    if (lockedFuelTarget != null) {
      if (simTimeSec >= fuelLockExpireSec) {
        // Timed out trying to reach this ball: blacklist its pocket for 8 s and move on
        ignoredFuelPos = lockedFuelTarget;
        ignoreFuelUntilSec = simTimeSec + 8.0;
        lockedFuelTarget = null;
      } else {
        Translation2d tracked = fieldSim.findNearestFuelInXRange(lockedFuelTarget, minX, maxX);
        if (tracked != null
            && !RebuiltFieldSimulator.isUnreachablePocket(tracked.getX(), tracked.getY())
            && tracked.getDistance(lockedFuelTarget) <= 0.95) {
          lockedFuelTarget = tracked;
          return lockedFuelTarget;
        }
      }
    }
    Translation2d next =
        fieldSim.findBestSweepFuel(
            egoPos, swerve.getVxFieldMps(), swerve.getVyFieldMps(), minX, maxX);
    if (next != null
        && ignoredFuelPos != null
        && simTimeSec < ignoreFuelUntilSec
        && next.getDistance(ignoredFuelPos) <= 0.90) {
      next = fieldSim.findBestSweepFuel(new Translation2d(8.27, 4.03), 0.0, 0.0, 5.2, 11.0);
    }
    if (next == null && fallback != null) {
      next =
          fieldSim.findBestSweepFuel(
              egoPos,
              swerve.getVxFieldMps(),
              swerve.getVyFieldMps(),
              ourAlliance == AllianceSide.BLUE ? 0.05 : 6.3,
              ourAlliance == AllianceSide.BLUE ? 10.2 : 16.49);
    }
    lockedFuelTarget = next;
    fuelLockExpireSec = simTimeSec + 2.4;
    return next != null ? next : fallback;
  }

  private boolean isAnotherRobotInFrontOfIntake(Pose2d egoPose) {
    double heading = egoPose.getRotation().getRadians();
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    double rollerX = egoPose.getX() + 0.58 * cos;
    double rollerY = egoPose.getY() + 0.58 * sin;
    for (Translation2d other : fieldSim.getAllOtherRobotPositions()) {
      double distToRoller = Math.hypot(other.getX() - rollerX, other.getY() - rollerY);
      if (distToRoller < 0.88) {
        double dx = other.getX() - egoPose.getX();
        double dy = other.getY() - egoPose.getY();
        double lx = dx * cos + dy * sin;
        double ly = -dx * sin + dy * cos;
        if (lx > 0.20 && Math.abs(ly) < 0.85) {
          return true;
        }
      }
    }
    return false;
  }

  private Translation2d findBlockingOpponent(
      Translation2d egoPos, List<Translation2d> otherRobots) {
    if (latestPathWaypoints.size() < 2 || activeWaypointIdx >= latestPathWaypoints.size()) {
      return null;
    }
    Translation2d wp1 = latestPathWaypoints.get(activeWaypointIdx);
    Translation2d wp2 =
        (activeWaypointIdx + 1 < latestPathWaypoints.size())
            ? latestPathWaypoints.get(activeWaypointIdx + 1)
            : null;
    Translation2d closest = null;
    double bestDist = BLOCKED_CORRIDOR_RADIUS_M;
    for (Translation2d other : otherRobots) {
      double d = distancePointToSegment(other, egoPos, wp1);
      if (wp2 != null) {
        d = Math.min(d, distancePointToSegment(other, wp1, wp2));
      }
      if (d < bestDist) {
        bestDist = d;
        closest = other;
      }
    }
    return closest;
  }

  private static double polylineLength(List<Translation2d> pts) {
    double sum = 0.0;
    for (int i = 1; i < pts.size(); i++) {
      sum += pts.get(i - 1).getDistance(pts.get(i));
    }
    return sum;
  }

  private static double distancePointToSegment(Translation2d p, Translation2d a, Translation2d b) {
    double abx = b.getX() - a.getX();
    double aby = b.getY() - a.getY();
    double lenSq = abx * abx + aby * aby;
    if (lenSq < 1e-6) {
      return p.getDistance(a);
    }
    double t =
        Math.max(
            0.0,
            Math.min(1.0, ((p.getX() - a.getX()) * abx + (p.getY() - a.getY()) * aby) / lenSq));
    double projX = a.getX() + t * abx;
    double projY = a.getY() + t * aby;
    return Math.hypot(p.getX() - projX, p.getY() - projY);
  }

  private boolean canShootOnTheMoveNow(
      TacticalRecommendation rec,
      RebuiltShiftSchedule.ShiftState shift,
      Translation2d egoPos,
      Translation2d ourHub) {
    boolean inZone =
        ourAlliance == AllianceSide.BLUE ? egoPos.getX() <= 4.0 : egoPos.getX() >= 12.54;
    return !rec.stowMechanisms()
        && shift.ourHubActive()
        && mechanism.getHeldFuelCount() > 0
        && inZone
        && egoPos.getDistance(ourHub) >= SOTM_MIN_RANGE_M
        && egoPos.getDistance(ourHub) <= SOTM_MAX_RANGE_M;
  }

  private static double wrapRadians(double rad) {
    double r = (rad + Math.PI) % (2.0 * Math.PI);
    if (r < 0.0) {
      r += 2.0 * Math.PI;
    }
    return r - Math.PI;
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

  public RebuiltFieldSimulator getFieldSim() {
    return fieldSim;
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

  public YaeceInputRecorder getInputRecorder() {
    return inputRecorder;
  }

  public int getTotalSelfScored() {
    return totalSelfScored;
  }

  public int getSotmShotsFired() {
    return sotmShotsFired;
  }

  public int getAlternatePathReplans() {
    return alternatePathReplans;
  }

  public boolean isLatestHazardAutoTuck() {
    return latestHazardAutoTuck;
  }

  public double getSimTimeSec() {
    return simTimeSec;
  }

  public SeasonConfig getSeason() {
    return season;
  }
}
