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
 * 8-FUEL Auto preload, active Shoot-on-the-Move, live observed alliance/opponent scores, and
 * dynamic YAPL {@link BitSetThetaStarPathfinder} + {@link AttcCbfSafetyFilter} alternate-path
 * replanning around blocking opponents).
 */
public final class RebuiltRobotContainer {
  private static final double SOTM_MIN_RANGE_M = 1.6;
  private static final double SOTM_MAX_RANGE_M = 3.6;
  private static final double REPLAN_INTERVAL_SEC = 0.28;
  private static final double BLOCKED_CORRIDOR_RADIUS_M = 1.25;
  private static final double WAYPOINT_HANDOFF_RADIUS_M = 0.55;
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
            swerve::driveToPose,
            rec -> swerve.driveToPose(rec.targetPose3d().toPose2d()),
            rec -> swerve.driveToPose(rec.targetPose3d().toPose2d()),
            mechanism::stowCommand);

    this.diagnosticReport = YaeceDiagnostic.generateReport(season, yaece, hooks);
    this.yaplNavGrid = buildStaticNavGrid(season);
    this.yaplPathfinder = new BitSetThetaStarPathfinder(yaplNavGrid);
    this.attcCbfFilter =
        new AttcCbfSafetyFilter(1.15, 0.22, SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS);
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
      grid.addStaticRect(minX, minY, maxX, maxY, 0.45);
    }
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

    // 1. Step fast game-playing allies & opponents and feed live observations into YAECE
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

    // 4. Determine continuous drive goal (real 20s Auto sweep + zero-hesitation Teleop cycling)
    Translation2d ourHub = ourAlliance == AllianceSide.BLUE ? BLUE_HUB : RED_HUB;
    Translation2d egoPos = swerve.getPose2d().getTranslation();
    Translation2d goalPos = resolveContinuousGoal(rec, shift, egoPos);

    // 5. Dynamic YAPL NavGrid + BitSetThetaStarPathfinder alternate-path replanning
    List<Translation2d> oppPositions = fieldSim.getOpponentPositions();
    boolean pathBlocked = isActivePathBlocked(egoPos, oppPositions);
    boolean needsReplan =
        latestPathWaypoints.size() < 2
            || pathBlocked
            || (simTimeSec - lastReplanSec) >= REPLAN_INTERVAL_SEC
            || latestPathWaypoints.get(latestPathWaypoints.size() - 1).getDistance(goalPos) > 0.75;

    if (needsReplan) {
      yaplNavGrid.clearDynamicObstacles();
      for (Translation2d opp : oppPositions) {
        if (opp.getDistance(egoPos) > 0.95) {
          yaplNavGrid.addDynamicCircle(opp, 0.72);
        }
      }
      List<Translation2d> planned = yaplPathfinder.findPath(egoPos, goalPos).orElse(List.of());
      if (planned.size() >= 2) {
        latestPathWaypoints = planned;
        activeWaypointIdx = 1;
      } else {
        latestPathWaypoints = List.of(egoPos, goalPos);
        activeWaypointIdx = 1;
      }
      if (pathBlocked) {
        alternatePathReplans++;
      }
      lastReplanSec = simTimeSec;
    }

    // Advance t-ratio handoff waypoint smoothly without stopping
    while (activeWaypointIdx < latestPathWaypoints.size() - 1
        && egoPos.getDistance(latestPathWaypoints.get(activeWaypointIdx))
            < WAYPOINT_HANDOFF_RADIUS_M) {
      activeWaypointIdx++;
    }
    Translation2d activeTarget =
        activeWaypointIdx < latestPathWaypoints.size()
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

    boolean canShootOnTheMove =
        !rec.stowMechanisms()
            && rec.intent() != EncounterIntent.DEFEND_INTERCEPT
            && shift.ourHubActive()
            && mechanism.getHeldFuelCount() > 0
            && !latestHazardAutoTuck
            && (ourAlliance == AllianceSide.BLUE ? egoPos.getX() <= 4.0 : egoPos.getX() >= 12.54)
            && egoPos.getDistance(ourHub) >= SOTM_MIN_RANGE_M
            && egoPos.getDistance(ourHub) <= SOTM_MAX_RANGE_M;

    OptionalDouble omegaOverride = OptionalDouble.empty();
    double desiredHeadingRad =
        Math.atan2(activeTarget.getY() - egoPos.getY(), activeTarget.getX() - egoPos.getX());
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

    // 7. Continuous velocity command + YAPL AttcCbfSafetyFilter (zero stop-and-go hesitation)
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
      cbfObstacles.add(new AttcCbfSafetyFilter.AdversarialObstacle(opp, 0.0, 0.0, 0.72, 2.5, 0.06));
    }
    ChassisVelocities safeVel =
        attcCbfFilter.filter(egoPos, new ChassisVelocities(vxCmd, vyCmd, omegaCmd), cbfObstacles);
    swerve.stepVelocity(safeVel.vx, safeVel.vy, safeVel.omega, dtSec);

    Pose2d driveWaypoint = new Pose2d(activeTarget, Rotation2d.fromRadians(desiredHeadingRad));
    double cgExtension = (mechanism.isStowed() || latestHazardAutoTuck) ? 0.0 : 0.25;
    latestAlign =
        Optional.of(
            polarAlign.calculate(
                swerve.getPose2d(), driveWaypoint, simTimeSec, cgExtension, omegaOverride));

    // Publish live YAPL Theta* path & trench tuck state to AdvantageScope NT4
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

    // 8. Continuous roller intake + active Shoot-on-the-Move firing
    if (!rec.stowMechanisms()
        && mechanism.canIntakeMore()
        && fieldSim.tryConsumeNearestFuel(swerve.getPose2d().getTranslation())) {
      mechanism.tryIntakeOne();
    }
    if (canShootOnTheMove && mechanism.tryShootOne()) {
      String siteId =
          (rec.intent() == EncounterIntent.SCORE
                  && rec.targetId() != null
                  && !rec.targetId().isBlank())
              ? rec.targetId()
              : "alliance_hub_close";
      yaece.recordSelfScored(siteId, "fuel", shift.period(), simTimeSec);
      totalSelfScored++;
      if (Math.hypot(swerve.getVxFieldMps(), swerve.getVyFieldMps()) > 0.5) {
        sotmShotsFired++;
      }
    }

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

  private Translation2d resolveContinuousGoal(
      TacticalRecommendation rec, RebuiltShiftSchedule.ShiftState shift, Translation2d egoPos) {
    // 20s Autonomous: shoot 8 preloaded FUEL on the move, sweep Neutral Zone, then dump
    if (simTimeSec <= 20.0) {
      if (simTimeSec < 3.5 && mechanism.getHeldFuelCount() > 0) {
        return new Translation2d(3.8, 4.4);
      }
      if (simTimeSec < 12.5 && mechanism.getHeldFuelCount() < 24) {
        Translation2d nearest = fieldSim.findNearestFuel(egoPos);
        return nearest != null ? nearest : new Translation2d(7.4, 4.2);
      }
      return new Translation2d(3.4, 3.6);
    }

    if (rec.intent() == EncounterIntent.DEFEND_INTERCEPT) {
      return rec.targetPose3d().toPose2d().getTranslation();
    }
    // Never hesitate in IDLE: keep gathering Neutral Zone FUEL or sweeping through shooting arc
    if (shift.ourHubActive() && mechanism.getHeldFuelCount() >= 8) {
      return new Translation2d(3.2, egoPos.getY() > 4.0 ? 5.1 : 2.9);
    }
    if (mechanism.canIntakeMore()) {
      Translation2d nearest = fieldSim.findNearestFuel(egoPos);
      if (nearest != null) {
        return nearest;
      }
    }
    if (rec.intent() != EncounterIntent.IDLE) {
      return rec.targetPose3d().toPose2d().getTranslation();
    }
    return new Translation2d(3.0, 4.0);
  }

  private boolean isActivePathBlocked(Translation2d egoPos, List<Translation2d> oppPositions) {
    if (latestPathWaypoints.size() < 2 || activeWaypointIdx >= latestPathWaypoints.size()) {
      return false;
    }
    Translation2d nextWp = latestPathWaypoints.get(activeWaypointIdx);
    for (Translation2d opp : oppPositions) {
      if (distancePointToSegment(opp, egoPos, nextWp) < BLOCKED_CORRIDOR_RADIUS_M) {
        return true;
      }
    }
    return false;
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
    return p.getDistance(new Translation2d(a.getX() + t * abx, a.getY() + t * aby));
  }

  private static double wrapRadians(double rad) {
    double r = (rad + Math.PI) % (2.0 * Math.PI);
    if (r < 0.0) {
      r += 2.0 * Math.PI;
    }
    return r - Math.PI;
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

  public int getSotmShotsFired() {
    return sotmShotsFired;
  }

  public int getAlternatePathReplans() {
    return alternatePathReplans;
  }
}
