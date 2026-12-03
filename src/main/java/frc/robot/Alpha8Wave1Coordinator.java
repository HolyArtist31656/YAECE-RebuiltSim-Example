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
import yapl.core.config.YaplRobotPhysicalSpec;
import yapl.core.config.YaplUniversalConfig;
import yapl.core.nav.DisabledRobotObstaclePromoter;
import yapl.core.nav.NavGrid;
import yapl.core.trajectory.YaplPath;
import yapl.core.trajectory.YaplPathImporter;

/**
 * End-to-end Wave 1 integration coordinator exercising YACS CAD mass extraction, standalone YAPL
 * config export and generic path import, YAECE offline TBA/Statbotics Empirical Bayes priors,
 * capability profiles, simulated mid-match disconnect FDD, and YAPL static obstacle promotion.
 */
public final class Alpha8Wave1Coordinator {

  /** Immutable summary of the Wave 1 cross-library verification run. */
  public record Wave1Summary(
      boolean yaplConfigValid,
      boolean genericPathImported,
      int resolvedOpponentCount,
      double shrunkenOpponentEpa,
      TrackedRobotHealthStatus detectedStatus,
      double defenseValueAfterDisable,
      boolean deadRobotCellBlocked) {}

  private Alpha8Wave1Coordinator() {}

  public static Wave1Summary runEndToEndVerification() {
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

    YaplUniversalConfig config =
        YaplUniversalConfig.builder()
            .fromPhysicalSpec(physicalSpec)
            .maxLinearVelocityMps(4.5)
            .maxLinearAccelerationMps2(10.0)
            .maxAngularVelocityDegPerSec(540.0)
            .maxAngularAccelerationDegPerSec2(720.0)
            .build();
    boolean configOk = config.toYaplConfigJson().contains("robotLengthMeters");

    YaplPath importedPath =
        YaplPathImporter.importPathJson("[[1.5, 4.0, 0.0], [5.5, 4.0, 0.0]]", "Wave1Sprint");
    boolean pathOk = importedPath.waypoints().size() == 2 && importedPath.totalTimeSeconds() > 0.0;

    String cacheJson =
        """
        {
          "eventKey": "2027mndu",
          "seasonYear": 2027,
          "matches": [
            {
              "matchNumber": 1,
              "redTeams": [2181, 254, 1678],
              "blueTeams": [6328, 2056, 1114]
            }
          ],
          "statboticsPriors": [
            {"teamNumber": 6328, "epaTotal": 64.0, "climbSuccessRate": 0.9}
          ]
        }
        """;
    TbaEventCache cache = TbaEventCache.fromJson(cacheJson);
    MatchRoster roster = cache.rosterForMatch(1, 2181).orElseThrow();
    double priorEpa = cache.priorForTeam(6328).orElseThrow().epaTotal();
    double shrunkenEpa =
        EmpiricalBayesTeamEstimator.normalNormalShrinkage(priorEpa, 72.0, 2, 36.0, 36.0);

    RobotCapabilityProfile oppProfile =
        new RobotCapabilityProfile(6328, 2, 3.0, 4.9, 6.5, 0.35, 0.25, 0.4, true, 0.6, 4.0, 0.9);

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
        oppProfile.defenseValuePerSecond(shrunkenEpa / 150.0, 4.8, !status.isConfirmedInactive());
    NavGrid navGrid = new NavGrid(16.54, 8.21, 0.25);
    DisabledRobotObstaclePromoter promoter = new DisabledRobotObstaclePromoter(0.45, 0.10);
    if (status.isConfirmedInactive()) {
      promoter.promote("opp-6328", lastPose.getTranslation(), 0.45);
      promoter.stampIntoNavGrid(navGrid);
    }
    boolean blocked =
        navGrid.isBlocked(navGrid.worldToCol(lastPose.getX()), navGrid.worldToRow(lastPose.getY()));

    return new Wave1Summary(
        configOk,
        pathOk,
        roster.opponentTeamNumbers().size(),
        shrunkenEpa,
        status,
        defenseVal,
        blocked);
  }
}
