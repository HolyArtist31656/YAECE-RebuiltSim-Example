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
import org.wpilib.networktables.StructPublisher;
import yacsim.core.advantagescope.AdvantageScopeComponentBridge;
import yacsim.core.physics.RobotBoundaryConfig;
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
import yaece.tactics.MechanismSafetyConfig;
import yaece.tactics.PolarAutoAlignController;
import yaece.tactics.RobotKinematicsSpec;
import yaece.tactics.ShootOnTheMoveSolver;
import yaece.tactics.ShuttleStrategyConfig;
import yaece.tactics.TacticalCycleArbiter;
import yaece.tactics.TacticalCycleConfig;
import yaece.tactics.TacticalRecommendation;
import yaece.tactics.TargetLockConfig;
import yaece.tactics.YaeceDiagnostic;
import yaece.tactics.YaeceEngine;
import yaece.world.TrackedRobot;
import yapl.core.nav.BitSetThetaStarPathfinder;
import yapl.core.nav.DynamicAvoidanceConfig;
import yapl.core.nav.NavGrid;
import yapl.core.safety.AttcCbfSafetyFilter;

/**
 * Full-stack WPILib 2027 robot container modeled on 6328 Darwin (150 lb, 4.2 m/s, 40-FUEL hopper,
 * 8-FUEL Auto preload), refactored onto the merged YAPL #28, YACS #25, and YAECE #26 library APIs:
 *
 * <ul>
 *   <li>YAPL #28: {@link NavGrid#sealNarrowGaps}, {@link DynamicAvoidanceConfig}, {@link
 *       BitSetThetaStarPathfinder#findPathWithStaticFallback}, and {@link
 *       AttcCbfSafetyFilter#softYieldDefaults}.
 *   <li>YACS #25: {@link RobotBoundaryConfig#clampInsideWalls} and {@link
 *       AdvantageScopeComponentBridge#buildComponentPoses}.
 *   <li>YAECE #26: {@link TacticalCycleArbiter}, {@link TacticalCycleConfig}, {@link
 *       ShuttleStrategyConfig}, {@link TargetLockConfig}, {@link MechanismSafetyConfig}, and {@link
 *       yaece.ledger.MatchScoreLedger#getEstimatedOpponentScore()}.
 * </ul>
 */
public final class RebuiltRobotContainer {
  private static final double SOTM_MIN_RANGE_M = 1.15;
  private static final double SOTM_MAX_RANGE_M = 3.6;
  private static final double BLOCKED_CORRIDOR_RADIUS_M = 1.15;
  private static final double WAYPOINT_HANDOFF_RADIUS_M = 0.55;
  private static final double BYPASS_COMMIT_SEC = 0.65;
  private static final double MIN_SEAL_ROBOT_WIDTH_M = 0.95;
  private static final int PRELOAD_STAGE_FUEL_THRESHOLD = 24;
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
  private final DynamicAvoidanceConfig dynamicAvoidanceConfig;
  private final AttcCbfSafetyFilter attcCbfFilter;
  private final PolarAutoAlignController polarAlign;
  private final ShootOnTheMoveSolver sotmSolver;
  private List<Translation2d> prevFloorFuelPositions = List.of();
  private double prevFuelSampleTimeSec = -1.0;
  private List<Translation2d> latestOtherRobotPositions = List.of();
  private Translation2d clumpBlacklistedCenter = null;
  private double clumpBlacklistUntilSec = -10.0;
  private double clumpLockExpireSec = -10.0;
  private final YaeceInputRecorder inputRecorder;
  private final TacticalCycleArbiter cycleArbiter;
  private final ShuttleStrategyConfig shuttleConfig;
  private final MechanismSafetyConfig mechanismSafety;
  private final RobotBoundaryConfig robotBoundary;
  private final PlannerBackend plannerBackend;
  private final PathPlannerAdStarBackend pathPlannerAdStar;
  private final boolean sharedArenaMode;
  private StructPublisher<Pose3d> robotPosePub = null;
  private Translation2d externalOtherRobotPos = null;
  private boolean lastIntakeDeployed = false;
  private long totalReplanNanos = 0L;
  private int totalReplans = 0;
  private double totalDistanceTraveledMeters = 0.0;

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

  // Library-backed cycle state + locked targets
  private EncounterIntent currentCycleIntent = EncounterIntent.SCORE;
  private Translation2d lockedFuelTarget = null;
  private Translation2d lockedShootPose = null;

  // Anti-ping-pong corridor hysteresis & progress watchdog
  private int committedBypassSide = 0; // -1 = South, 0 = none, +1 = North
  private double bypassLockUntilSec = -10.0;
  private double lastProgressCheckSec = 0.0;
  private Translation2d lastProgressPos;
  private int autoPass =
      0; // 0=preload dump, 1=pass1 gather, 2=pass1 dump, 3=pass2 gather, 4=pass2 dump
  private double darwinHoodDeltaRad = 0.0;
  private double darwinIntakeAngleRad = Math.toRadians(147.5); // 147.5 deg stowed -> 0 deg deployed
  private double darwinTrashCompactorZ = 0.554692;
  private Translation2d escapeTarget = null;
  private double escapeUntilSec = -10.0;

  private Optional<ShootOnTheMoveSolver.SotmSolution> latestSotm = Optional.empty();
  private Optional<PolarAutoAlignController.ChassisVelocityCommand> latestAlign = Optional.empty();
  private List<Translation2d> latestPathWaypoints = List.of();
  private int activeWaypointIdx = 1;
  private boolean latestHazardAutoTuck = false;

  public RebuiltRobotContainer(
      AllianceSide ourAlliance, AllianceSide autoWinner, boolean enableNetworkTables) {
    this(
        ourAlliance,
        autoWinner,
        enableNetworkTables,
        null,
        PlannerBackend.YAPL_THETA_STAR_CBF,
        null);
  }

  public RebuiltRobotContainer(
      AllianceSide ourAlliance,
      AllianceSide autoWinner,
      boolean enableNetworkTables,
      RebuiltFieldSimulator sharedFieldSim,
      PlannerBackend plannerBackend,
      String ntPrefix) {
    this.ourAlliance = ourAlliance;
    this.plannerBackend = plannerBackend;
    this.sharedArenaMode = sharedFieldSim != null;
    this.season = SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json");
    ScoutingPriorRegistry priors = ScoutingPriorRegistry.fromJson(DEFAULT_SCOUTING_JSON);
    this.yaece =
        YaeceEngine.builder(season)
            .withAlliance(ourAlliance)
            .withKinematics(RobotKinematicsSpec.FRC_SWERVE_DEFAULT)
            .withScoutingPriors(priors)
            .build();

    if (enableNetworkTables) {
      if (ntPrefix == null || "blue".equals(ntPrefix)) {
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
        if ("blue".equals(ntPrefix)) {
          this.robotPosePub = yacSimTable.getStructTopic("RobotPose3d", Pose3d.struct).publish();
        }
      } else {
        NetworkTable redTel = NetworkTableInstance.getDefault().getTable("yaece/" + ntPrefix);
        this.plannedPathPub = redTel.getStructArrayTopic("plannedPath", Pose3d.struct).publish();
        this.hazardTuckPub = redTel.getBooleanTopic("hazardAutoTuckActive").publish();
        NetworkTable yacSimTable = NetworkTableInstance.getDefault().getTable("YACSim");
        this.robotPosePub =
            yacSimTable.getStructTopic("RedPathPlannerPose3d", Pose3d.struct).publish();
        this.darwinComponentsPub =
            yacSimTable
                .getStructArrayTopic("RedPathPlannerComponentPoses", Pose3d.struct)
                .publish();
      }
    }

    Pose2d startPose =
        ourAlliance == AllianceSide.BLUE
            ? new Pose2d(2.2, 4.0, new Rotation2d())
            : new Pose2d(14.34, 4.0, Rotation2d.fromRadians(Math.PI));

    this.swerve = new SimSwerveSubsystem(startPose);
    this.lastProgressPos = startPose.getTranslation();
    this.mechanism =
        new SimFuelMechanism(
            SimFuelMechanism.DARWIN_HOPPER_CAPACITY, SimFuelMechanism.DARWIN_AUTO_PRELOAD);
    this.fieldSim = sharedFieldSim != null ? sharedFieldSim : new RebuiltFieldSimulator(season);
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
    this.pathPlannerAdStar =
        plannerBackend == PlannerBackend.PATHPLANNER_LOCAL_ADSTAR
            ? new PathPlannerAdStarBackend(season)
            : null;
    this.dynamicAvoidanceConfig = DynamicAvoidanceConfig.defaults();
    this.attcCbfFilter =
        AttcCbfSafetyFilter.softYieldDefaults(SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS);
    this.polarAlign = new PolarAutoAlignController();
    this.sotmSolver =
        new ShootOnTheMoveSolver(ShootOnTheMoveSolver.Config.REBUILT_DEFAULT, d -> 0.14 + 0.16 * d);
    this.inputRecorder = new YaeceInputRecorder();
    this.shuttleConfig = ShuttleStrategyConfig.defaults();
    this.cycleArbiter =
        new TacticalCycleArbiter(
            TacticalCycleConfig.defaults(),
            shuttleConfig,
            TargetLockConfig.defaults().toBuilder().tightCornerExclusionMeters(0.32).build());
    this.mechanismSafety = MechanismSafetyConfig.defaults();
    this.robotBoundary = RobotBoundaryConfig.defaults();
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
    // Seal narrow pockets behind Blue & Red Towers plus any sub-robot-width corridor gaps
    grid.addStaticRect(0.0, 3.05, 1.15, 5.05, 0.32);
    grid.addStaticRect(15.39, 3.05, 16.54, 5.05, 0.32);
    grid.sealNarrowGaps(MIN_SEAL_ROBOT_WIDTH_M);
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

  public TacticalRecommendation stepPeriodicWithOpponent(double dtSec, Translation2d otherPos) {
    this.externalOtherRobotPos = otherPos;
    return stepPeriodic(dtSec);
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
    if (!sharedArenaMode) {
      fieldSim.stepAgents(
          dtSec, simTimeSec, swerve.getPose2d().getTranslation(), blueHubActive, redHubActive);
    }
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
        && liveOpponentScore > 0
        && liveOpponentScore >= yaece.getLedger().getEstimatedOpponentScore()) {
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
    List<Translation2d> oppPositions =
        sharedArenaMode
            ? (externalOtherRobotPos != null ? List.of(externalOtherRobotPos) : List.of())
            : fieldSim.getAllOtherRobotPositions();
    if ((simTimeSec - lastProgressCheckSec) >= dynamicAvoidanceConfig.stuckWindowSec()) {
      double moved = egoPos.getDistance(lastProgressPos);
      if (moved < dynamicAvoidanceConfig.minProgressMeters()
          && egoPos.getDistance(goalPos) > 0.70
          && currentCycleIntent != EncounterIntent.HOLD_STAGE
          && !canShootOnTheMoveNow(rec, shift, egoPos, ourHub)) {
        committedBypassSide = committedBypassSide >= 0 ? -1 : 1;
        bypassLockUntilSec = simTimeSec + BYPASS_COMMIT_SEC;
        double escX =
            egoPos.getX() > 5.0 ? 8.27 : (ourAlliance == AllianceSide.BLUE ? 2.65 : 13.89);
        double escY = egoPos.getY() >= 4.03 ? 2.40 : 5.80;
        escapeTarget = new Translation2d(escX, escY);
        escapeUntilSec = simTimeSec + dynamicAvoidanceConfig.escapeDurationSec();
        lockedFuelTarget = null;
        cycleArbiter.clearTargetLock();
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
            || (pathBlocked
                && (simTimeSec - lastReplanSec) >= dynamicAvoidanceConfig.replanCooldownSec())
            || latestPathWaypoints.get(latestPathWaypoints.size() - 1).getDistance(goalPos) > 0.85;

    if (needsReplan) {
      Translation2d safeStart =
          fieldSim.resolveStaticCollisions(egoPos, RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.14);
      yaplNavGrid.clearDynamicObstacles();
      List<Translation2d> dynamicAgents =
          dynamicAvoidanceConfig.avoidAllies() ? oppPositions : fieldSim.getOpponentPositions();
      for (Translation2d opp : dynamicAgents) {
        if (opp.getDistance(safeStart) > 0.90 && opp.getDistance(goalPos) > 0.90) {
          yaplNavGrid.addDynamicCircle(opp, dynamicAvoidanceConfig.robotInflationMeters());
        }
      }

      if (pathBlocked && !bypassLocked) {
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

      long replanStartNs = System.nanoTime();
      List<Translation2d> planned =
          plannerBackend == PlannerBackend.PATHPLANNER_LOCAL_ADSTAR
              ? pathPlannerAdStar.plan(
                  safeStart, goalPos, dynamicAgents, dynamicAvoidanceConfig.robotInflationMeters())
              : planObstacleSafePath(safeStart, goalPos);
      totalReplanNanos += (System.nanoTime() - replanStartNs);
      totalReplans++;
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
    boolean lowWindow =
        shift.secondsRemainingInWindow() <= 4.5 || shift.matchTimeRemainingSec() <= 4.5;
    boolean activelySweepingNearbyFuel = currentCycleIntent == EncounterIntent.GATHER && !lowWindow;
    boolean canShootOnTheMove =
        !rec.stowMechanisms()
            && rec.intent() != EncounterIntent.DEFEND_INTERCEPT
            && shift.ourHubActive()
            && mechanism.getHeldFuelCount() > 0
            && !latestHazardAutoTuck
            && !activelySweepingNearbyFuel
            && inAllianceShootZone
            && egoPos.getDistance(ourHub) >= SOTM_MIN_RANGE_M
            && egoPos.getDistance(ourHub) <= SOTM_MAX_RANGE_M;

    // 7. Continuous velocity command + YAPL soft-yield AttcCbfSafetyFilter
    latestOtherRobotPositions = oppPositions;
    double dx = activeTarget.getX() - egoPos.getX();
    double dy = activeTarget.getY() - egoPos.getY();
    double distToWp = Math.hypot(dx, dy);
    boolean atFinalWaypoint = activeWaypointIdx >= latestPathWaypoints.size() - 1;
    double desiredSpeed;
    if (currentCycleIntent == EncounterIntent.HOLD_STAGE || (atFinalWaypoint && distToWp < 0.65)) {
      desiredSpeed = distToWp > 0.16 ? Math.min(3.0, distToWp * 2.8) : 0.0;
    } else {
      desiredSpeed =
          distToWp > 0.10
              ? Math.min(SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS, Math.max(1.8, distToWp * 3.8))
              : 0.0;
    }
    double vxCmd = distToWp > 1e-4 ? (dx / distToWp) * desiredSpeed : 0.0;
    double vyCmd = distToWp > 1e-4 ? (dy / distToWp) * desiredSpeed : 0.0;

    List<AttcCbfSafetyFilter.AdversarialObstacle> cbfObstacles =
        new ArrayList<>(oppPositions.size());
    for (Translation2d opp : oppPositions) {
      cbfObstacles.add(new AttcCbfSafetyFilter.AdversarialObstacle(opp, 0.0, 0.0, 0.42, 1.4, 0.04));
    }
    ChassisVelocities safeVel =
        plannerBackend == PlannerBackend.PATHPLANNER_LOCAL_ADSTAR
            ? new ChassisVelocities(vxCmd, vyCmd, 0.0)
            : attcCbfFilter.filter(egoPos, new ChassisVelocities(vxCmd, vyCmd, 0.0), cbfObstacles);

    // Compute heading AFTER CBF so front intake (+X) points along the actual travel vector
    OptionalDouble omegaOverride = OptionalDouble.empty();
    double desiredHeadingRad = swerve.getPose2d().getRotation().getRadians();
    if (canShootOnTheMove || (currentCycleIntent == EncounterIntent.SCORE && inAllianceShootZone)) {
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
      double travelSpeed = Math.hypot(safeVel.vx, safeVel.vy);
      if (travelSpeed >= 0.30) {
        desiredHeadingRad = Math.atan2(safeVel.vy, safeVel.vx);
        if (currentCycleIntent == EncounterIntent.GATHER && lockedFuelTarget != null) {
          double distToFuel = egoPos.getDistance(lockedFuelTarget);
          if (distToFuel >= 0.35 && distToFuel <= 1.25) {
            double fuelBearing =
                Math.atan2(
                    lockedFuelTarget.getY() - egoPos.getY(),
                    lockedFuelTarget.getX() - egoPos.getX());
            double deltaAngle = wrapRadians(fuelBearing - desiredHeadingRad);
            if (Math.abs(deltaAngle) <= Math.toRadians(50.0)) {
              double blend = 0.65 * (1.25 - distToFuel) / (1.25 - 0.35);
              desiredHeadingRad = wrapRadians(desiredHeadingRad + blend * deltaAngle);
            }
          }
        }
      } else if (currentCycleIntent == EncounterIntent.GATHER
          && lockedFuelTarget != null
          && egoPos.getDistance(lockedFuelTarget) >= 0.35
          && egoPos.getDistance(lockedFuelTarget) <= 1.50) {
        desiredHeadingRad =
            Math.atan2(
                lockedFuelTarget.getY() - egoPos.getY(), lockedFuelTarget.getX() - egoPos.getX());
      }
    }

    double headingErr =
        wrapRadians(desiredHeadingRad - swerve.getPose2d().getRotation().getRadians());
    double rawOmegaCmd =
        omegaOverride.isPresent()
            ? headingErr * 5.0 + omegaOverride.getAsDouble()
            : headingErr * 8.5;
    double omegaCmd = Math.max(-10.0, Math.min(10.0, rawOmegaCmd));
    swerve.stepVelocity(safeVel.vx, safeVel.vy, omegaCmd, dtSec);

    // 8a. Directional multi-ball front roller intake guarded by YAECE MechanismSafetyConfig
    boolean robotBlockingFrontIntake =
        mechanismSafety.isIntakeThreatened(swerve.getPose2d(), oppPositions);
    boolean intakeDeployed =
        !rec.stowMechanisms()
            && !latestHazardAutoTuck
            && !robotBlockingFrontIntake
            && currentCycleIntent == EncounterIntent.GATHER
            && mechanism.canIntakeMore();
    if (intakeDeployed) {
      int room = mechanism.getMaxCapacity() - mechanism.getHeldFuelCount();
      int grabbed = fieldSim.consumeFuelInFrontRoller(swerve.getPose2d(), Math.min(3, room));
      for (int i = 0; i < grabbed; i++) {
        mechanism.tryIntakeOne();
      }
    }

    // Enforce hard 6-robot rigid-body separation, rotated-bumper wall clamping, and 3D FUEL physics
    lastIntakeDeployed = intakeDeployed;
    Translation2d resolvedEgo =
        sharedArenaMode
            ? fieldSim.resolveStaticCollisions(
                swerve.getPose2d().getTranslation(), RebuiltFieldSimulator.ROBOT_RADIUS_M)
            : fieldSim.resolveAllRobotCollisions(
                swerve.getPose2d().getTranslation(),
                swerve.getPose2d().getRotation().getRadians(),
                intakeDeployed,
                swerve.getVxFieldMps(),
                swerve.getVyFieldMps(),
                dtSec);
    if (simTimeSec <= 20.0) {
      double autoX =
          ourAlliance == AllianceSide.BLUE
              ? Math.min(7.82, resolvedEgo.getX())
              : Math.max(8.72, resolvedEgo.getX());
      resolvedEgo = new Translation2d(autoX, resolvedEgo.getY());
    }
    if (currentCycleIntent == EncounterIntent.DEFEND_INTERCEPT && simTimeSec >= 125.0) {
      double g420X =
          ourAlliance == AllianceSide.BLUE
              ? Math.min(14.0, resolvedEgo.getX())
              : Math.max(2.5, resolvedEgo.getX());
      resolvedEgo = new Translation2d(g420X, resolvedEgo.getY());
    }
    double liveIntakeExtM =
        0.30 * Math.max(0.0, 1.0 - darwinIntakeAngleRad / Math.toRadians(147.5));
    resolvedEgo =
        robotBoundary.clampInsideWalls(
            resolvedEgo, swerve.getPose2d().getRotation().getRadians(), liveIntakeExtM);
    totalDistanceTraveledMeters += egoPos.getDistance(resolvedEgo);
    swerve.setPosition(resolvedEgo, liveIntakeExtM);
    if (robotPosePub != null) {
      robotPosePub.set(swerve.getPose3d());
    }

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

    // 8b. Active SOTM firing + Neutral-to-Alliance shuttling gated by YAECE ShuttleStrategyConfig
    Pose2d postPose = swerve.getPose2d();
    Translation2d postPos = postPose.getTranslation();

    boolean canShuttleNow =
        shuttleConfig.isShuttlingAllowed(shift.ourHubActive(), shift.secondsRemainingInWindow())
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
   * Publishes 6328 Mechanical Advantage's exact 4-component Darwin linkage poses via {@link
   * AdvantageScopeComponentBridge#buildComponentPoses}: {@code [hoodPose, intakePose,
   * frontHopperPose, trashCompactorPose]}.
   */
  private void publishDarwinComponentPoses(
      double dtSec, boolean intakeDeployed, boolean activelyLaunching) {
    if (darwinComponentsPub == null) {
      return;
    }
    double robotToPivotX = 12.480 * 0.0254;
    double pivotToSlotYOffset = 2.393 * 0.0254;
    double pivotToWasherNorm = 7.204 * 0.0254;
    double slotStartToHopperX = 6.789 * 0.0254;
    double slotAngle = Math.toRadians(70.0);

    double targetIntakeAngle = intakeDeployed ? 0.0 : Math.toRadians(147.5);
    darwinIntakeAngleRad += (targetIntakeAngle - darwinIntakeAngleRad) * Math.min(1.0, dtSec * 8.0);

    double pivotToWasherX = pivotToWasherNorm * Math.cos(darwinIntakeAngleRad);
    double slotToWasherY = pivotToWasherNorm * Math.sin(darwinIntakeAngleRad) - pivotToSlotYOffset;
    double washerToSlotX = slotToWasherY / Math.tan(slotAngle);
    double robotToHopperX = robotToPivotX + pivotToWasherX + washerToSlotX + slotStartToHopperX;

    double targetHood = activelyLaunching ? 0.30 : 0.0;
    darwinHoodDeltaRad += (targetHood - darwinHoodDeltaRad) * Math.min(1.0, dtSec * 9.0);
    double fillFrac = (double) mechanism.getHeldFuelCount() / mechanism.getMaxCapacity();
    double targetCompactorZ = 0.554692 - (activelyLaunching ? 0.06 * fillFrac : 0.0);
    darwinTrashCompactorZ +=
        (targetCompactorZ - darwinTrashCompactorZ) * Math.min(1.0, dtSec * 6.0);

    Pose3d hoodPose =
        new Pose3d(
            new Translation3d(-0.2634, 0.0, 0.4866),
            new Rotation3d(0.0, Math.toRadians(-10.0) + darwinHoodDeltaRad, 0.0));
    Pose3d intakePose =
        new Pose3d(
            new Translation3d(robotToPivotX, 0.0, 0.186),
            new Rotation3d(0.0, -darwinIntakeAngleRad, 0.0));
    Pose3d frontHopperPose =
        new Pose3d(new Translation3d(robotToHopperX, 0.0, 0.37), new Rotation3d());
    Pose3d trashCompactorPose =
        new Pose3d(new Translation3d(0.01, 0.0, darwinTrashCompactorZ), new Rotation3d());

    darwinComponentsPub.set(
        AdvantageScopeComponentBridge.buildComponentPoses(
            4, List.of(hoodPose, intakePose, frontHopperPose, trashCompactorPose)));
  }

  private List<Translation2d> planObstacleSafePath(Translation2d start, Translation2d goal) {
    Optional<List<Translation2d>> planned =
        yaplPathfinder.findPathWithStaticFallback(start, goal, dynamicAvoidanceConfig);
    if (planned.isPresent() && planned.get().size() >= 2) {
      return planned.get();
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
      currentCycleIntent = EncounterIntent.DEFEND_INTERCEPT;
      lockedFuelTarget = null;
      cycleArbiter.clearTargetLock();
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
          currentCycleIntent = EncounterIntent.SCORE;
          return isBlue ? new Translation2d(3.0, 4.8) : new Translation2d(13.5, 4.8);
        }
      }
      if (autoPass == 1) {
        if (held >= 18 || simTimeSec >= 7.6) {
          autoPass = 2;
          lockedFuelTarget = null;
          cycleArbiter.clearTargetLock();
        } else {
          currentCycleIntent = EncounterIntent.GATHER;
          return approachFuelWithFrontRoller(
              acquireOrHoldFuelTarget(
                  egoPos,
                  isBlue ? 5.2 : 8.74,
                  isBlue ? 7.80 : 11.3,
                  isBlue ? new Translation2d(7.2, 5.4) : new Translation2d(9.3, 5.4)));
        }
      }
      if (autoPass == 2) {
        if (held == 0) {
          autoPass = simTimeSec < 14.5 ? 3 : 4;
        } else {
          currentCycleIntent = EncounterIntent.SCORE;
          return isBlue ? new Translation2d(2.85, 5.20) : new Translation2d(13.69, 5.20);
        }
      }
      if (autoPass == 3) {
        if (held >= 18 || simTimeSec >= 16.0) {
          autoPass = 4;
          lockedFuelTarget = null;
          cycleArbiter.clearTargetLock();
        } else {
          currentCycleIntent = EncounterIntent.GATHER;
          return approachFuelWithFrontRoller(
              acquireOrHoldFuelTarget(
                  egoPos,
                  isBlue ? 5.2 : 8.74,
                  isBlue ? 7.80 : 11.3,
                  isBlue ? new Translation2d(7.2, 2.7) : new Translation2d(9.3, 2.7)));
        }
      }
      currentCycleIntent = EncounterIntent.SCORE;
      lockedFuelTarget = null;
      cycleArbiter.clearTargetLock();
      return isBlue ? new Translation2d(2.85, 2.90) : new Translation2d(13.69, 2.90);
    }

    // Schmitt-trigger Teleop / Endgame cycle transitions delegated to YAECE TacticalCycleArbiter
    boolean hubActive = shift.ourHubActive();
    EncounterIntent evaluated =
        cycleArbiter.evaluateCycleIntent(
            hubActive,
            shift.secondsRemainingInWindow(),
            shift.matchTimeRemainingSec(),
            held,
            mechanism.getMaxCapacity());
    if (!hubActive
        && !shuttleConfig.isShuttlingAllowed(hubActive, shift.secondsRemainingInWindow())) {
      currentCycleIntent =
          held >= PRELOAD_STAGE_FUEL_THRESHOLD ? EncounterIntent.SCORE : EncounterIntent.GATHER;
    } else {
      currentCycleIntent = evaluated;
    }

    if (currentCycleIntent == EncounterIntent.SCORE) {
      lockedFuelTarget = null;
      cycleArbiter.clearTargetLock();
      if (lockedShootPose == null) {
        double shootX = isBlue ? 2.75 : 13.79;
        double shootY = egoPos.getY() >= 4.03 ? 5.30 : 2.75;
        lockedShootPose = new Translation2d(shootX, shootY);
      }
      return lockedShootPose;
    }

    lockedShootPose = null;
    if (currentCycleIntent == EncounterIntent.SHUTTLE) {
      lockedFuelTarget = null;
      cycleArbiter.clearTargetLock();
      double shuttleX = isBlue ? 6.10 : 10.44;
      double shuttleY = egoPos.getY() >= 4.03 ? 5.60 : 2.50;
      return new Translation2d(shuttleX, shuttleY);
    }

    // GATHER: prioritize open non-corner Alliance Zone FUEL when Hub active, else sweep Neutral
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
   * clear of the wall while its extended front roller (+0.18..+0.82 m) sweeps the wall clean.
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
    List<Translation2d> candidates = fieldSim.getFloorFuelPositionsInXRange(minX, maxX);
    if (candidates.isEmpty() && fallback != null) {
      double wideMinX = ourAlliance == AllianceSide.BLUE ? 0.05 : (simTimeSec <= 20.0 ? 8.39 : 6.3);
      double wideMaxX =
          ourAlliance == AllianceSide.BLUE ? (simTimeSec <= 20.0 ? 8.15 : 10.2) : 16.49;
      candidates = fieldSim.getFloorFuelPositionsInXRange(wideMinX, wideMaxX);
    }
    if (candidates.isEmpty()) {
      lockedFuelTarget = null;
      return fallback;
    }

    // 1. Estimate per-ball velocity from previous tick & project forward under rolling friction
    double sampleDt = (prevFuelSampleTimeSec >= 0.0) ? (simTimeSec - prevFuelSampleTimeSec) : 0.0;
    boolean validDt = sampleDt > 1e-4 && sampleDt <= 0.25 && !prevFloorFuelPositions.isEmpty();
    List<Translation2d> predicted = new ArrayList<>(candidates.size());
    for (Translation2d pt : candidates) {
      if (pt == null) {
        continue;
      }
      boolean nearX = pt.getX() < 0.32 || pt.getX() > RebuiltFieldSimulator.FIELD_LENGTH_M - 0.32;
      boolean nearY = pt.getY() < 0.32 || pt.getY() > RebuiltFieldSimulator.FIELD_WIDTH_M - 0.32;
      if (nearX && nearY) {
        continue;
      }
      if (clumpBlacklistedCenter != null
          && simTimeSec < clumpBlacklistUntilSec
          && pt.getDistance(clumpBlacklistedCenter) <= 0.90) {
        continue;
      }
      double bvx = 0.0;
      double bvy = 0.0;
      if (validDt) {
        Translation2d closestPrev = null;
        double bestPrevDist = 0.40;
        for (Translation2d prevPt : prevFloorFuelPositions) {
          double d = pt.getDistance(prevPt);
          if (d < bestPrevDist) {
            bestPrevDist = d;
            closestPrev = prevPt;
          }
        }
        if (closestPrev != null) {
          bvx = (pt.getX() - closestPrev.getX()) / sampleDt;
          bvy = (pt.getY() - closestPrev.getY()) / sampleDt;
          double spd = Math.hypot(bvx, bvy);
          if (spd > 4.5) {
            bvx *= 4.5 / spd;
            bvy *= 4.5 / spd;
          }
        }
      }
      double bSpeed = Math.hypot(bvx, bvy);
      double distNow = egoPos.getDistance(pt);
      double tLead = bSpeed > 0.08 ? Math.min(1.25, Math.min(distNow / 3.8, bSpeed / 0.95)) : 0.0;
      double decelFactor = bSpeed > 1e-4 ? (0.5 * 0.95 * tLead * tLead / bSpeed) : 0.0;
      double predX =
          Math.max(
              0.20,
              Math.min(
                  RebuiltFieldSimulator.FIELD_LENGTH_M - 0.20,
                  pt.getX() + bvx * tLead - bvx * decelFactor));
      double predY =
          Math.max(
              0.20,
              Math.min(
                  RebuiltFieldSimulator.FIELD_WIDTH_M - 0.20,
                  pt.getY() + bvy * tLead - bvy * decelFactor));
      if (simTimeSec <= 20.0) {
        predX = ourAlliance == AllianceSide.BLUE ? Math.min(8.15, predX) : Math.max(8.39, predX);
      }
      predicted.add(new Translation2d(predX, predY));
    }
    prevFloorFuelPositions = List.copyOf(candidates);
    prevFuelSampleTimeSec = simTimeSec;

    if (predicted.isEmpty()) {
      lockedFuelTarget = null;
      return fallback;
    }

    // 2. Track existing lock with 2.4 s timeout blacklisting
    Translation2d trackedLock = null;
    if (lockedFuelTarget != null) {
      if (simTimeSec >= clumpLockExpireSec) {
        clumpBlacklistedCenter = lockedFuelTarget;
        clumpBlacklistUntilSec = simTimeSec + 8.0;
        lockedFuelTarget = null;
      } else {
        double bestTrackDist = 0.95;
        for (Translation2d p : predicted) {
          double d = p.getDistance(lockedFuelTarget);
          if (d <= bestTrackDist) {
            bestTrackDist = d;
            trackedLock = p;
          }
        }
      }
    }

    // 3. Maximize expected FUEL/s = P_avail * min(clumpYield, remainingCapacity) / T_hat
    int remCap = Math.max(1, mechanism.getMaxCapacity() - mechanism.getHeldFuelCount());
    double egoVx = swerve.getVxFieldMps();
    double egoVy = swerve.getVyFieldMps();
    double egoSpeed = Math.hypot(egoVx, egoVy);
    double dirX = egoSpeed > 0.25 ? egoVx / egoSpeed : 0.0;
    double dirY = egoSpeed > 0.25 ? egoVy / egoSpeed : 0.0;

    Translation2d bestTarget = null;
    double bestUtility = -1.0;
    for (int i = 0; i < predicted.size(); i++) {
      Translation2d pi = predicted.get(i);
      double rawYield = 1.0;
      for (int j = 0; j < predicted.size(); j++) {
        if (i == j) {
          continue;
        }
        double dIJ = pi.getDistance(predicted.get(j));
        if (dIJ < 1.35) {
          rawYield += (1.0 - dIJ / 1.35);
        }
      }
      double effYield = Math.min(rawYield, (double) remCap);
      double egoDist = egoPos.getDistance(pi);

      double availProb = 1.0;
      for (Translation2d other : latestOtherRobotPositions) {
        double otherDist = other.getDistance(pi);
        if (otherDist < 2.2 && otherDist + 0.90 < egoDist) {
          availProb = 0.35;
          break;
        }
      }

      double turnTime = 0.0;
      if (egoSpeed > 0.25 && egoDist > 0.20) {
        double dot =
            ((pi.getX() - egoPos.getX()) * dirX + (pi.getY() - egoPos.getY()) * dirY) / egoDist;
        turnTime = 0.5 * (1.0 - dot) * 0.55;
      }

      double tHat = (egoDist / 3.8) + turnTime + (0.22 * effYield) + 0.35;
      double utility = (availProb * effYield) / tHat;
      if (trackedLock != null && pi.getDistance(trackedLock) <= 0.35) {
        utility *= 1.15;
      }
      if (utility > bestUtility) {
        bestUtility = utility;
        bestTarget = pi;
      }
    }

    if (bestTarget != null) {
      if (lockedFuelTarget == null || bestTarget.getDistance(lockedFuelTarget) > 0.95) {
        clumpLockExpireSec = simTimeSec + 2.4;
      }
      lockedFuelTarget = bestTarget;
      return bestTarget;
    }
    lockedFuelTarget = null;
    return fallback;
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

  public TacticalCycleArbiter getCycleArbiter() {
    return cycleArbiter;
  }

  public ShuttleStrategyConfig getShuttleStrategyConfig() {
    return shuttleConfig;
  }

  public MechanismSafetyConfig getMechanismSafetyConfig() {
    return mechanismSafety;
  }

  public DynamicAvoidanceConfig getDynamicAvoidanceConfig() {
    return dynamicAvoidanceConfig;
  }

  public AttcCbfSafetyFilter getAttcCbfFilter() {
    return attcCbfFilter;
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

  public PlannerBackend getPlannerBackend() {
    return plannerBackend;
  }

  public int getTotalReplans() {
    return totalReplans;
  }

  public double getAvgReplanMicros() {
    return totalReplans == 0 ? 0.0 : (totalReplanNanos / 1000.0) / totalReplans;
  }

  public double getTotalDistanceTraveledMeters() {
    return totalDistanceTraveledMeters;
  }

  public boolean isLastIntakeDeployed() {
    return lastIntakeDeployed;
  }

  public double getLiveIntakeExtensionMeters() {
    return 0.30 * Math.max(0.0, 1.0 - darwinIntakeAngleRad / Math.toRadians(147.5));
  }
}
