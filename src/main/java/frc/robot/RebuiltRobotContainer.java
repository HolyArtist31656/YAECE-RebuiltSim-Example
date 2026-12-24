// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import frc.robot.sim.BlueCornerFrame;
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
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import yacsim.core.advantagescope.AdvantageScopeTrajectoryBridge;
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
import yaece.tactics.ClumpSelectionConfig;
import yaece.tactics.EncounterHeadingConfig;
import yaece.tactics.EncounterHeadingController;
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
import yaece.tactics.ZoneConstraintEnforcer;
import yaece.world.TrackedRobot;
import yapl.core.FieldCoordinateSystem;
import yapl.core.nav.DynamicAvoidanceConfig;
import yapl.core.nav.DynamicPathFollower;
import yapl.core.nav.DynamicPathFollowerConfig;
import yapl.core.nav.NavGrid;
import yapl.core.safety.AttcCbfSafetyFilter;

/**
 * Slimmed-down WPILib 2027 team template modeled on 6328 Darwin, delegating pathfinding, obstacle
 * avoidance, cycle/clump arbitration, heading control, zone clamping, and AdvantageScope bridges to
 * YAPL, YAECE, and YACS library APIs.
 *
 * <p>Positions in this class are in the {@link BlueCornerFrame} of the simulated match. YAECE takes
 * and returns the field frame of WPILib 2027, so each call to it converts.
 */
public final class RebuiltRobotContainer {
  private static final double FIELD_LENGTH_M = 16.54;
  private static final double FIELD_WIDTH_M = 8.21;
  private static final double MIDLINE_X_M = 8.27;
  private static final double SOTM_MIN_RANGE_M = 1.15;
  private static final double SOTM_MAX_RANGE_M = 3.6;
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
  private final DynamicAvoidanceConfig dynamicAvoidanceConfig;
  private final ShuttleStrategyConfig shuttleStrategyConfig;
  private final MechanismSafetyConfig mechanismSafetyConfig;
  private final AttcCbfSafetyFilter attcCbfFilter;
  private final DynamicPathFollower pathFollower;
  private final TacticalCycleArbiter cycleArbiter;
  private final EncounterHeadingController headingController;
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
  private boolean autoSyncObservedScores = true;
  private double simTimeSec = 0.0;
  private int totalSelfScored = 0;
  private int sotmShotsFired = 0;
  private int lastPushedAllianceScore = -1;
  private int lastPushedOpponentScore = -1;
  private double darwinIntakeAngleRad = Math.toRadians(147.5);
  private double darwinHoodDeltaRad = 0.0;
  private double darwinTrashCompactorZ = 0.554692;
  private boolean latestHazardAutoTuck = false;
  private Translation2d lockedShootPose = null;
  private int lastObservedReplans = 0;

  private Optional<ShootOnTheMoveSolver.SotmSolution> latestSotm = Optional.empty();
  private Optional<PolarAutoAlignController.ChassisVelocityCommand> latestAlign = Optional.empty();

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
    this.mechanism =
        new SimFuelMechanism(
            SimFuelMechanism.DARWIN_HOPPER_CAPACITY, SimFuelMechanism.DARWIN_AUTO_PRELOAD);
    this.fieldSim = new RebuiltFieldSimulator(season);
    this.shiftSchedule = new RebuiltShiftSchedule(ourAlliance, autoWinner);
    this.hooks =
        YamsSwerveHooks.create(
            pose -> swerve.driveToPose(BlueCornerFrame.fromWpilib(pose)),
            rec -> swerve.driveToPose(targetInSim(rec)),
            rec -> swerve.driveToPose(targetInSim(rec)),
            mechanism::stowCommand);
    this.diagnosticReport = YaeceDiagnostic.generateReport(season, yaece, hooks);

    NavGrid navGrid = buildStaticNavGrid(season);
    this.dynamicAvoidanceConfig = DynamicAvoidanceConfig.defaults();
    this.shuttleStrategyConfig = ShuttleStrategyConfig.defaults();
    this.mechanismSafetyConfig = MechanismSafetyConfig.defaults();
    this.attcCbfFilter =
        AttcCbfSafetyFilter.softYieldDefaults(SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS);
    this.pathFollower =
        new DynamicPathFollower(
            navGrid,
            dynamicAvoidanceConfig,
            DynamicPathFollowerConfig.builder()
                .maxLinearSpeedMps(SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS)
                .minCruiseSpeedMps(2.0)
                .finalSlowdownRadiusMeters(0.35)
                .build());
    this.cycleArbiter =
        new TacticalCycleArbiter(
            TacticalCycleConfig.defaults(),
            shuttleStrategyConfig,
            TargetLockConfig.defaults(),
            ClumpSelectionConfig.defaults());
    this.headingController = new EncounterHeadingController(EncounterHeadingConfig.defaults());
    this.polarAlign = new PolarAutoAlignController();
    this.sotmSolver =
        new ShootOnTheMoveSolver(ShootOnTheMoveSolver.Config.REBUILT_DEFAULT, d -> 0.14 + 0.16 * d);
    this.inputRecorder = new YaeceInputRecorder();
  }

  private static NavGrid buildStaticNavGrid(SeasonConfig season) {
    NavGrid grid =
        new NavGrid(FIELD_LENGTH_M, FIELD_WIDTH_M, 0.25, FieldCoordinateSystem.BLUE_WALL);
    for (StaticObstacleSpec obs : season.staticObstacles()) {
      if (!obs.blocksChassis()) {
        continue;
      }
      List<Translation2d> poly =
          BlueCornerFrame.fromWpilib(season.resolvedObstaclePolygon(obs, AllianceSide.BLUE));
      double minX = Double.POSITIVE_INFINITY;
      double minY = Double.POSITIVE_INFINITY;
      double maxX = Double.NEGATIVE_INFINITY;
      double maxY = Double.NEGATIVE_INFINITY;
      for (Translation2d pt : poly) {
        minX = Math.min(minX, pt.getX());
        minY = Math.min(minY, pt.getY());
        maxX = Math.max(maxX, pt.getX());
        maxY = Math.max(maxY, pt.getY());
      }
      grid.addStaticRect(minX, minY, maxX, maxY, 0.36);
    }
    // Seal narrow pockets behind Blue & Red Towers without blocking Ramp/Trench lanes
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

    fieldSim.stepAgents(
        dtSec, simTimeSec, swerve.getPose2d().getTranslation(), blueHubActive, redHubActive);
    List<GamePieceObservation6DoF> pieces = fieldSim.observeGamePieces(simTimeSec);
    List<RobotObservation> robots = fieldSim.observeOtherRobots(simTimeSec, simTimeSec);
    yaece.updateEgoPose(BlueCornerFrame.toWpilib(swerve.getPose3d()), simTimeSec);
    yaece.feedGamePieces(pieces);
    yaece.feedRobots(robots);
    yaece.setDynamicKeyActive("hub_active", shift.ourHubActive());
    yaece.setDynamicKeyTimeRemaining("hub_active", shift.secondsRemainingInWindow());

    syncObservedScores();

    var inventory = mechanism.toInventoryState();
    TacticalRecommendation rec =
        yaece.updateAndEvaluate(
            simTimeSec, inventory, shift.period(), shift.matchTimeRemainingSec());
    bindScoutingTracksOnce();

    Pose2d egoPose = swerve.getPose2d();
    Translation2d egoPos = egoPose.getTranslation();
    List<Translation2d> otherRobots = fieldSim.getAllOtherRobotPositions();
    Translation2d hub = ourAlliance == AllianceSide.BLUE ? BLUE_HUB : RED_HUB;
    boolean inAuto = simTimeSec < 20.0;

    // 1. Tactical cycle + predictive clump selection via YAECE TacticalCycleArbiter
    int held = mechanism.getHeldFuelCount();
    int capacity = mechanism.getMaxCapacity();
    EncounterIntent cycleIntent =
        cycleArbiter.evaluateCycleIntent(
            shift.ourHubActive(),
            shift.secondsRemainingInWindow(),
            shift.matchTimeRemainingSec(),
            held,
            capacity);

    boolean isBlue = ourAlliance == AllianceSide.BLUE;
    List<Translation2d> floorFuel = fieldSim.getFloorFuelPositions();
    Optional<Translation2d> lockedFuel = Optional.empty();
    if (inAuto) {
      double minGatherX = isBlue ? 0.4 : MIDLINE_X_M + 0.5;
      double maxGatherX = isBlue ? MIDLINE_X_M - 0.5 : 16.1;
      List<Translation2d> autoFuel = filterReachableFuel(floorFuel, minGatherX, maxGatherX);
      if (!autoFuel.isEmpty()) {
        lockedFuel =
            selectClumpTarget(
                egoPos,
                autoFuel,
                otherRobots,
                Math.max(1, capacity - held),
                minGatherX,
                maxGatherX);
      }
    } else {
      if (shift.ourHubActive()) {
        double ownMinX = isBlue ? 0.25 : 12.44;
        double ownMaxX = isBlue ? 4.00 : 16.29;
        List<Translation2d> ownFuel = filterReachableFuel(floorFuel, ownMinX, ownMaxX);
        if (!ownFuel.isEmpty()) {
          lockedFuel =
              selectClumpTarget(
                  egoPos, ownFuel, otherRobots, Math.max(1, capacity - held), ownMinX, ownMaxX);
        }
      }
      if (lockedFuel.isEmpty()) {
        double neutralMinX = isBlue ? 5.25 : 6.30;
        double neutralMaxX = isBlue ? 10.20 : 11.29;
        List<Translation2d> neutralFuel = filterReachableFuel(floorFuel, neutralMinX, neutralMaxX);
        if (!neutralFuel.isEmpty()) {
          lockedFuel =
              selectClumpTarget(
                  egoPos,
                  neutralFuel,
                  otherRobots,
                  Math.max(1, capacity - held),
                  neutralMinX,
                  neutralMaxX);
        }
      }
    }

    boolean inAllianceShootZone = isBlue ? egoPos.getX() <= 4.0 : egoPos.getX() >= 12.54;
    boolean inDefenseMode =
        rec.intent() == EncounterIntent.DEFEND_INTERCEPT
            || rec.intent() == EncounterIntent.DEFEND_PIN_RETREAT;
    boolean preStageForShift =
        !shift.ourHubActive() && shift.secondsRemainingInWindow() <= 6.5 && held >= 24;

    Translation2d rawGoal;
    boolean holdAtGoal = false;
    if (inDefenseMode) {
      lockedShootPose = null;
      Translation2d defPt = targetInSim(rec).getTranslation();
      double safeX = isBlue ? Math.min(13.2, defPt.getX()) : Math.max(3.3, defPt.getX());
      double safeY = Math.max(0.75, Math.min(7.45, defPt.getY()));
      rawGoal = new Translation2d(safeX, safeY);
    } else if (cycleIntent == EncounterIntent.SCORE
        || cycleIntent == EncounterIntent.HOLD_STAGE
        || preStageForShift) {
      if (lockedShootPose == null) {
        double shootX = isBlue ? 2.75 : 13.79;
        double shootY = egoPos.getY() >= 4.03 ? 5.30 : 2.75;
        lockedShootPose = new Translation2d(shootX, shootY);
      }
      rawGoal = lockedShootPose;
      holdAtGoal = inAllianceShootZone && egoPos.getDistance(lockedShootPose) <= 0.45;
    } else if (cycleIntent == EncounterIntent.SHUTTLE) {
      lockedShootPose = null;
      double shuttleX = isBlue ? 6.10 : 10.44;
      double shuttleY = egoPos.getY() >= 4.03 ? 5.60 : 2.50;
      rawGoal = new Translation2d(shuttleX, shuttleY);
    } else if (lockedFuel.isPresent()) {
      lockedShootPose = null;
      rawGoal =
          BlueCornerFrame.fromWpilib(
              cycleArbiter.offsetWallHuggingTarget(
                  BlueCornerFrame.toWpilib(lockedFuel.get()),
                  BlueCornerFrame.FIELD_LENGTH_M,
                  BlueCornerFrame.FIELD_WIDTH_M));
    } else {
      lockedShootPose = null;
      rawGoal = new Translation2d(isBlue ? 7.5 : 9.0, 5.2);
    }

    if (inAuto) {
      rawGoal =
          BlueCornerFrame.fromWpilib(
              ZoneConstraintEnforcer.clampToOwnHalfForAuto(
                  BlueCornerFrame.toWpilib(rawGoal),
                  ourAlliance,
                  0.0,
                  RebuiltFieldSimulator.ROBOT_RADIUS_M));
    } else if (simTimeSec >= 125.0) {
      rawGoal =
          BlueCornerFrame.fromWpilib(
              ZoneConstraintEnforcer.clampOutsideOpponentEndgameZone(
                  BlueCornerFrame.toWpilib(rawGoal),
                  ourAlliance,
                  BlueCornerFrame.toWpilibX(14.0),
                  BlueCornerFrame.toWpilibX(2.5)));
    }
    Translation2d safeGoal =
        fieldSim.resolveStaticCollisions(rawGoal, RebuiltFieldSimulator.ROBOT_RADIUS_M + 0.14);

    // 2. Live Theta* + corridor hysteresis + soft-yield aTTC-CBF via YAPL DynamicPathFollower
    ChassisVelocities safeTrans =
        pathFollower.computeVelocity(egoPos, safeGoal, otherRobots, simTimeSec, holdAtGoal);
    int replansNow = pathFollower.getAlternatePathReplans();
    if (replansNow != lastObservedReplans) {
      lastObservedReplans = replansNow;
      cycleArbiter.clearTargetLock();
    }

    // 3. Hazard tuck + travel-aligned intake + Alliance-Zone-gated SOTM heading
    latestHazardAutoTuck =
        HazardAutoTuck.shouldAutoStow(
            BlueCornerFrame.toWpilib(egoPos),
            -swerve.getVxFieldMps(),
            -swerve.getVyFieldMps(),
            season,
            ourAlliance,
            shift.period(),
            shift.matchTimeRemainingSec(),
            1.1);

    double distToHub = egoPos.getDistance(hub);
    boolean canShootOnTheMove =
        shift.ourHubActive()
            && !rec.stowMechanisms()
            && !latestHazardAutoTuck
            && !inDefenseMode
            && inAllianceShootZone
            && held > 0
            && distToHub >= SOTM_MIN_RANGE_M
            && distToHub <= SOTM_MAX_RANGE_M;
    Translation3d hub3d = new Translation3d(hub.getX(), hub.getY(), 1.83);
    EncounterHeadingController.HeadingCommand headingCmd =
        headingController.compute(
            egoPose,
            swerve.getVxFieldMps(),
            swerve.getVyFieldMps(),
            swerve.getOmegaRadPerSec(),
            safeTrans.vx,
            safeTrans.vy,
            cycleIntent,
            canShootOnTheMove,
            hub3d,
            lockedFuel.orElse(null),
            sotmSolver);
    latestSotm = headingCmd.sotmSolution();
    if (rec.stowMechanisms() || latestHazardAutoTuck) {
      mechanism.stow();
    } else {
      mechanism.deployForOffense();
    }

    swerve.stepVelocity(safeTrans.vx, safeTrans.vy, headingCmd.omegaRadPerSec(), dtSec);

    // 4. Directional front-roller intake + 6-robot rigid-body resolution
    boolean intakeDeployed =
        !rec.stowMechanisms()
            && !latestHazardAutoTuck
            && !isAnotherRobotInFrontOfIntake(swerve.getPose2d(), otherRobots)
            && !inDefenseMode
            && !preStageForShift
            && cycleIntent == EncounterIntent.GATHER
            && mechanism.canIntakeMore();
    if (intakeDeployed) {
      int room = capacity - mechanism.getHeldFuelCount();
      int grabbed = fieldSim.consumeFuelInFrontRoller(swerve.getPose2d(), Math.min(3, room));
      for (int i = 0; i < grabbed; i++) {
        mechanism.tryIntakeOne();
      }
    }

    Translation2d resolvedEgo =
        fieldSim.resolveAllRobotCollisions(
            swerve.getPose2d().getTranslation(),
            swerve.getPose2d().getRotation().getRadians(),
            intakeDeployed,
            swerve.getVxFieldMps(),
            swerve.getVyFieldMps(),
            dtSec);
    double liveIntakeExtM =
        0.30 * Math.max(0.0, 1.0 - darwinIntakeAngleRad / Math.toRadians(147.5));
    swerve.setPosition(resolvedEgo, liveIntakeExtM);

    Pose2d driveWaypoint =
        new Pose2d(safeGoal, Rotation2d.fromRadians(headingCmd.desiredHeadingRad()));
    double cgExtension = (mechanism.isStowed() || latestHazardAutoTuck) ? 0.0 : 0.25;
    latestAlign =
        Optional.of(
            polarAlign.calculate(
                swerve.getPose2d(),
                driveWaypoint,
                simTimeSec,
                cgExtension,
                OptionalDouble.of(headingCmd.omegaRadPerSec())));

    // 5. AdvantageScope telemetry via YACS AdvantageScopeTrajectoryBridge
    if (plannedPathPub != null) {
      plannedPathPub.set(
          AdvantageScopeTrajectoryBridge.toTrajectoryPoses(
              BlueCornerFrame.toWpilib(pathFollower.getActiveWaypoints()), 0.05));
    }
    if (hazardTuckPub != null) {
      hazardTuckPub.set(latestHazardAutoTuck);
    }

    // 6. Active SOTM firing + inactive-shift shuttling
    Pose2d postPose = swerve.getPose2d();
    Translation2d postPos = postPose.getTranslation();
    boolean inAllianceShootZonePost =
        ourAlliance == AllianceSide.BLUE ? postPos.getX() <= 4.0 : postPos.getX() >= 12.54;
    boolean canShuttleNow =
        !shift.ourHubActive()
            && shift.secondsRemainingInWindow() > 6.5
            && !rec.stowMechanisms()
            && !inDefenseMode
            && !latestHazardAutoTuck
            && mechanism.getHeldFuelCount() > 0
            && postPos.getX() >= 5.2
            && postPos.getX() <= 11.3;

    boolean firedOrShuttled = false;
    if (canShootOnTheMove && inAllianceShootZonePost && mechanism.tryShootOne()) {
      String siteId =
          rec.intent() == EncounterIntent.SCORE
                  && rec.targetId() != null
                  && !rec.targetId().isBlank()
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
              BlueCornerFrame.toWpilib(swerve.getPose3d()),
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

  private static Pose2d targetInSim(TacticalRecommendation rec) {
    return BlueCornerFrame.fromWpilib(rec.targetPose3d().toPose2d());
  }

  private Optional<Translation2d> selectClumpTarget(
      Translation2d egoPos,
      List<Translation2d> fuel,
      List<Translation2d> otherRobots,
      int room,
      double minX,
      double maxX) {
    return cycleArbiter
        .selectOptimalClumpTarget(
            BlueCornerFrame.toWpilib(egoPos),
            -swerve.getVxFieldMps(),
            -swerve.getVyFieldMps(),
            BlueCornerFrame.toWpilib(fuel),
            BlueCornerFrame.toWpilib(otherRobots),
            room,
            simTimeSec,
            BlueCornerFrame.FIELD_LENGTH_M,
            BlueCornerFrame.FIELD_WIDTH_M,
            BlueCornerFrame.toWpilibX(maxX),
            BlueCornerFrame.toWpilibX(minX))
        .map(BlueCornerFrame::fromWpilib);
  }

  private void syncObservedScores() {
    int liveAllianceScore = totalSelfScored + fieldSim.getAllyScoredPoints();
    int liveOpponentScore = fieldSim.getOpponentScoredPoints();
    if (autoSyncObservedScores
        && liveAllianceScore != lastPushedAllianceScore
        && liveAllianceScore >= yaece.getLedger().getEstimatedAllianceScore()) {
      yaece.getLedger().updateObservedAllianceScore(liveAllianceScore, simTimeSec);
      lastPushedAllianceScore = liveAllianceScore;
    }
    if (autoSyncObservedScores && liveOpponentScore != lastPushedOpponentScore) {
      yaece.getLedger().updateOpponentObservedScore(liveOpponentScore, simTimeSec);
      lastPushedOpponentScore = liveOpponentScore;
    }
    if (observedAlliancePub != null) {
      observedAlliancePub.set(liveAllianceScore);
    }
    if (opponentObservedPub != null) {
      opponentObservedPub.set(liveOpponentScore);
    }
  }

  private void bindScoutingTracksOnce() {
    if (scoutingTracksBound) {
      return;
    }
    List<TrackedRobot> opponents = yaece.getWorldSnapshot().opponents();
    int[] scoutedTeams = {254, 1678, 9999};
    for (int i = 0; i < Math.min(opponents.size(), scoutedTeams.length); i++) {
      yaece.bindOpponentTrackToTeam(opponents.get(i).trackId(), scoutedTeams[i]);
    }
    if (!opponents.isEmpty()) {
      scoutingTracksBound = true;
    }
  }

  private static List<Translation2d> filterReachableFuel(
      List<Translation2d> allFuel, double minX, double maxX) {
    List<Translation2d> out = new java.util.ArrayList<>(allFuel.size());
    for (Translation2d pt : allFuel) {
      double x = pt.getX();
      double y = pt.getY();
      boolean behindBlueTower = x < 1.35 && y > 2.85 && y < 5.25;
      boolean behindRedTower = x > 15.19 && y > 2.85 && y < 5.25;
      if (x >= minX && x <= maxX && y >= 0.55 && y <= 7.65 && !behindBlueTower && !behindRedTower) {
        out.add(pt);
      }
    }
    return out;
  }

  private static boolean isAnotherRobotInFrontOfIntake(
      Pose2d egoPose, List<Translation2d> otherRobots) {
    double cos = Math.cos(egoPose.getRotation().getRadians());
    double sin = Math.sin(egoPose.getRotation().getRadians());
    for (Translation2d other : otherRobots) {
      double dx = other.getX() - egoPose.getX();
      double dy = other.getY() - egoPose.getY();
      double fwd = dx * cos + dy * sin;
      double lat = Math.abs(-dx * sin + dy * cos);
      if (fwd > 0.1 && fwd < 1.35 && lat < 0.72) {
        return true;
      }
    }
    return false;
  }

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
    double robotToHopperX =
        robotToPivotX + pivotToWasherX + slotToWasherY / Math.tan(slotAngle) + slotStartToHopperX;

    double targetHood = activelyLaunching ? 0.30 : 0.0;
    darwinHoodDeltaRad += (targetHood - darwinHoodDeltaRad) * Math.min(1.0, dtSec * 9.0);
    double fillFrac = (double) mechanism.getHeldFuelCount() / mechanism.getMaxCapacity();
    double targetCompactorZ = 0.554692 - (activelyLaunching ? 0.06 * fillFrac : 0.0);
    darwinTrashCompactorZ +=
        (targetCompactorZ - darwinTrashCompactorZ) * Math.min(1.0, dtSec * 6.0);

    darwinComponentsPub.set(
        new Pose3d[] {
          new Pose3d(
              new Translation3d(-0.2634, 0.0, 0.4866),
              new Rotation3d(0.0, Math.toRadians(-10.0) + darwinHoodDeltaRad, 0.0)),
          new Pose3d(
              new Translation3d(robotToPivotX, 0.0, 0.186),
              new Rotation3d(0.0, -darwinIntakeAngleRad, 0.0)),
          new Pose3d(new Translation3d(robotToHopperX, 0.0, 0.37), new Rotation3d()),
          new Pose3d(new Translation3d(0.01, 0.0, darwinTrashCompactorZ), new Rotation3d())
        });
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
    return pathFollower.getAlternatePathReplans();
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

  public TacticalCycleArbiter getCycleArbiter() {
    return cycleArbiter;
  }

  public ShuttleStrategyConfig getShuttleStrategyConfig() {
    return shuttleStrategyConfig;
  }

  public MechanismSafetyConfig getMechanismSafetyConfig() {
    return mechanismSafetyConfig;
  }

  public DynamicAvoidanceConfig getDynamicAvoidanceConfig() {
    return dynamicAvoidanceConfig;
  }

  public AttcCbfSafetyFilter getAttcCbfFilter() {
    return attcCbfFilter;
  }
}
