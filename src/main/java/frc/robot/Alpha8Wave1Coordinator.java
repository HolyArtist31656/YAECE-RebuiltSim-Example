// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.CadMassProperties;
import yacsim.core.physics.CadPhysicalSpecExtractor;
import yacsim.core.sensors.SimulatedRobotFaultModel;
import yaece.scouting.EmpiricalBayesTeamEstimator;
import yaece.scouting.MatchRoster;
import yaece.scouting.RobotCapabilityProfile;
import yaece.scouting.TbaEventCache;
import yaece.world.DisabledRobotDetector;
import yaece.world.TrackedRobotHealthStatus;
import yapl.core.config.ChoreoConfigSync;
import yapl.core.config.PathPlannerConfigSync;
import yapl.core.config.YaplRobotPhysicalSpec;
import yapl.core.nav.DisabledRobotObstaclePromoter;
import yapl.core.nav.NavGrid;

/**
 * End-to-end Wave 1 (alpha8) integration coordinator exercising YACS CAD mass extraction, YAPL
 * PathPlanner/Choreo config sync, YAECE offline TBA/Statbotics Empirical Bayes priors, capability
 * profiles, simulated mid-match disconnect FDD, and YAPL static obstacle promotion.
 */
public final class Alpha8Wave1Coordinator {

  /** Immutable summary of the Wave 1 cross-library verification run. */
  public record Wave1Summary(
      boolean pathPlannerInSync,
      boolean choreoInSync,
      int resolvedOpponentCount,
      double shrunkenOpponentEpa,
      TrackedRobotHealthStatus detectedStatus,
      double defenseValueAfterDisable,
      boolean deadRobotCellBlocked) {}

  private Alpha8Wave1Coordinator() {}

  /**
   * Executes the full Wave 1 cross-library pipeline deterministically.
   *
   * @return verification summary across YACS, YAPL, and YAECE
   */
  public static Wave1Summary runEndToEndVerification() {
    // 1. Extract composite mass/MOI from YACS CAD properties -> seed YAPL single-source spec
    CadPhysicalSpecExtractor.ExtractedRobotMassSpec massSpec =
        CadPhysicalSpecExtractor.combine(
            List.of(
                new CadMassProperties(0.05, 46.0, new Translation3d(0.0, 0.0, 0.18), 2.5, 2.5, 4.4),
                new CadMassProperties(
                    0.01, 12.0, new Translation3d(-0.20, 0.0, 0.25), 0.2, 0.2, 0.3)));

    YaplRobotPhysicalSpec physicalSpec =
        new YaplRobotPhysicalSpec(
            true,
            massSpec.totalMassKg(),
            massSpec.yawMoiKgM2(),
            0.0508,
            6.12,
            4.8,
            1.15,
            "krakenX60FOC",
            60.0,
            502.65,
            7.09,
            0.28,
            0.28,
            0.28,
            -0.28,
            -0.28,
            0.28,
            -0.28,
            -0.28,
            0.89,
            0.89,
            0.0,
            0.0,
            540.0,
            720.0);

    String ppJson = PathPlannerConfigSync.mergeSettingsJson(null, physicalSpec);
    String chorJson = ChoreoConfigSync.mergeChorJson(null, physicalSpec);
    boolean ppOk = PathPlannerConfigSync.isSettingsInSync(ppJson, physicalSpec);
    boolean chorOk = ChoreoConfigSync.isChorInSync(chorJson, physicalSpec);

    // 2. Load offline TBA/Statbotics event cache -> blend scouting via Empirical Bayes
    String cacheJson =
        "{\"eventKey\":\"2027mndu\",\"seasonYear\":2027,\"matches\":[{\"matchNumber\":1,"
            + "\"redTeams\":[2181,254,1678],\"blueTeams\":[6328,2056,1114]}],"
            + "\"statboticsPriors\":[{\"teamNumber\":6328,\"epaTotal\":64.0,\"climbSuccessRate\":0.9}]}";
    TbaEventCache cache = TbaEventCache.fromJson(cacheJson);
    MatchRoster roster = cache.rosterForMatch(1, 2181).orElseThrow();
    double priorEpa = cache.priorForTeam(6328).orElseThrow().epaTotal();
    double shrunkenEpa =
        EmpiricalBayesTeamEstimator.normalNormalShrinkage(priorEpa, 72.0, 2, 36.0, 36.0);

    RobotCapabilityProfile oppProfile =
        new RobotCapabilityProfile(6328, 2, 3.0, 4.9, 6.5, 0.35, 0.25, 0.4, true, 0.6, 4.0, 0.9);

    // 3. Simulate disconnect in YACS -> detect in YAECE -> promote obstacle in YAPL
    SimulatedRobotFaultModel faultSim =
        new SimulatedRobotFaultModel(
            new Pose2d(6.0, 4.0, new Rotation2d()), 1.0, Double.POSITIVE_INFINITY, 5.0);
    DisabledRobotDetector detector = new DisabledRobotDetector(4.0, 2.0, 0.12, 0.30, 0.15);
    TrackedRobotHealthStatus status = TrackedRobotHealthStatus.ACTIVE;
    Pose2d lastPose = faultSim.currentPose();

    for (int tick = 0; tick <= 350; tick++) {
      double t = tick * 0.02;
      lastPose = faultSim.step(t, 2.5, 0.0, 0.0);
      status = detector.update("opp-6328", lastPose, t);
    }

    double defenseVal =
        oppProfile.defenseValuePerSecond(
            shrunkenEpa / 150.0, 4.8, !status.isConfirmedInactive());
    NavGrid navGrid = new NavGrid(16.54, 8.21, 0.25);
    DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);
    if (status.isConfirmedInactive()) {
      promoter.promote("opp-6328", lastPose.getTranslation(), 0.45);
      promoter.stampIntoNavGrid(navGrid);
    }
    boolean blocked =
        navGrid.isBlocked(navGrid.worldToCol(lastPose.getX()), navGrid.worldToRow(lastPose.getY()));

    return new Wave1Summary(
        ppOk,
        chorOk,
        roster.opponentTeamNumbers().size(),
        shrunkenEpa,
        status,
        defenseVal,
        blocked);
  }
}
