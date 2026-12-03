// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import frc.robot.sim.RebuiltFieldSimulator;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import yacsim.core.physics.GamePieceArenaPhysicsSim;
import yacsim.core.physics.RobotBoundaryConfig;
import yaece.ledger.OptimizationObjective;
import yaece.season.AllianceSide;
import yaece.season.SeasonConfig;

/**
 * 20-second Autonomous-only 1v1 head-to-head benchmark comparing two identical 6328 Darwin robots:
 * Blue using YAPL (BitSetThetaStarPathfinder + soft-yield AttcCbfSafetyFilter) vs. Red strictly
 * using PathPlanner's {@code LocalADStar}.
 */
public final class AutoHeadToHeadRunner {
  public static final double AUTO_DURATION_SEC = 20.0;

  public record BenchmarkResult(
      int blueYaplScored,
      int redAdStarScored,
      int blueYaplReplans,
      int redAdStarReplans,
      double blueAvgReplanUs,
      double redAvgReplanUs,
      double blueDistanceM,
      double redDistanceM,
      double blueFinalX,
      double redFinalX) {}

  private AutoHeadToHeadRunner() {}

  public static BenchmarkResult run(boolean nt4, boolean realtime) throws InterruptedException {
    SeasonConfig season =
        SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json");
    RebuiltFieldSimulator sharedSim = new RebuiltFieldSimulator(season);
    sharedSim.clearSimulatedAgents();

    RebuiltRobotContainer blueYapl =
        new RebuiltRobotContainer(
            AllianceSide.BLUE,
            AllianceSide.BLUE,
            nt4,
            sharedSim,
            PlannerBackend.YAPL_THETA_STAR_CBF,
            "blue");
    RebuiltRobotContainer redAdStar =
        new RebuiltRobotContainer(
            AllianceSide.RED,
            AllianceSide.BLUE,
            nt4,
            sharedSim,
            PlannerBackend.PATHPLANNER_LOCAL_ADSTAR,
            "red");

    blueYapl.getYaece().setOptimizationObjective(OptimizationObjective.RANKING_POINTS);
    redAdStar.getYaece().setOptimizationObjective(OptimizationObjective.RANKING_POINTS);

    StructArrayPublisher<Pose3d> fuelPub = null;
    DoublePublisher blueScorePub = null;
    DoublePublisher redScorePub = null;
    DoublePublisher blueUsPub = null;
    DoublePublisher redUsPub = null;
    if (nt4) {
      NetworkTable yacSimTel = NetworkTableInstance.getDefault().getTable("YACSim/Telemetry");
      fuelPub = yacSimTel.getStructArrayTopic("GamePieces", Pose3d.struct).publish();
      NetworkTable bench = NetworkTableInstance.getDefault().getTable("yaece/benchmark");
      blueScorePub = bench.getDoubleTopic("blueYaplScored").publish();
      redScorePub = bench.getDoubleTopic("redPathPlannerAdStarScored").publish();
      blueUsPub = bench.getDoubleTopic("blueYaplAvgReplanUs").publish();
      redUsPub = bench.getDoubleTopic("redPathPlannerAdStarAvgReplanUs").publish();
    }

    RobotBoundaryConfig boundary = RobotBoundaryConfig.defaults();
    double dt = 0.02;
    int totalTicks = (int) Math.round(AUTO_DURATION_SEC / dt);

    System.out.println(
        "=== 20s Autonomous 1v1 Head-to-Head: Blue (YAPL Theta* + aTTC-CBF) vs Red (PathPlanner LocalADStar) ===");
    for (int tick = 1; tick <= totalTicks; tick++) {
      double t = tick * dt;
      Translation2d bluePrev = blueYapl.getSwerve().getPose2d().getTranslation();
      Translation2d redPrev = redAdStar.getSwerve().getPose2d().getTranslation();

      blueYapl.stepPeriodicWithOpponent(dt, redPrev);
      redAdStar.stepPeriodicWithOpponent(dt, bluePrev);

      // Pairwise 2-robot physical separation
      Translation2d bp = blueYapl.getSwerve().getPose2d().getTranslation();
      Translation2d rp = redAdStar.getSwerve().getPose2d().getTranslation();
      double[] xs = new double[] {bp.getX(), rp.getX()};
      double[] ys = new double[] {bp.getY(), rp.getY()};
      boundary.resolveMultiRobotSpacing(xs, ys, 2);
      blueYapl
          .getSwerve()
          .setPosition(
              new Translation2d(Math.min(7.82, xs[0]), ys[0]),
              blueYapl.getLiveIntakeExtensionMeters());
      redAdStar
          .getSwerve()
          .setPosition(
              new Translation2d(Math.max(8.72, xs[1]), ys[1]),
              redAdStar.getLiveIntakeExtensionMeters());

      // Step shared 3D FUEL arena with only these 2 real Darwin robots
      var bluePose = blueYapl.getSwerve().getPose2d();
      var redPose = redAdStar.getSwerve().getPose2d();
      List<GamePieceArenaPhysicsSim.RobotBodyState> bodies =
          List.of(
              new GamePieceArenaPhysicsSim.RobotBodyState(
                  bluePose.getX(),
                  bluePose.getY(),
                  bluePose.getRotation().getRadians(),
                  blueYapl.getSwerve().getVxFieldMps(),
                  blueYapl.getSwerve().getVyFieldMps(),
                  RebuiltFieldSimulator.ROBOT_RADIUS_M,
                  blueYapl.isLastIntakeDeployed()),
              new GamePieceArenaPhysicsSim.RobotBodyState(
                  redPose.getX(),
                  redPose.getY(),
                  redPose.getRotation().getRadians(),
                  redAdStar.getSwerve().getVxFieldMps(),
                  redAdStar.getSwerve().getVyFieldMps(),
                  RebuiltFieldSimulator.ROBOT_RADIUS_M,
                  redAdStar.isLastIntakeDeployed()));
      sharedSim.stepSharedArenaOnly(dt, t, bodies);

      if (nt4) {
        fuelPub.set(sharedSim.getArenaPhysicsSim().getPiecePoses());
        blueScorePub.set(blueYapl.getTotalSelfScored());
        redScorePub.set(redAdStar.getTotalSelfScored());
        blueUsPub.set(blueYapl.getAvgReplanMicros());
        redUsPub.set(redAdStar.getAvgReplanMicros());
        NetworkTableInstance.getDefault().flush();
      }

      if (tick % 100 == 0 || tick == 1) {
        System.out.printf(
            "t=%4.1fs | BLUE(YAPL): Scored=%2d Held=%2d Pose=(%5.2f,%4.2f) | RED(PP-AD*): Scored=%2d Held=%2d Pose=(%5.2f,%4.2f)%n",
            t,
            blueYapl.getTotalSelfScored(),
            blueYapl.getMechanism().getHeldFuelCount(),
            bluePose.getX(),
            bluePose.getY(),
            redAdStar.getTotalSelfScored(),
            redAdStar.getMechanism().getHeldFuelCount(),
            redPose.getX(),
            redPose.getY());
      }

      if (realtime) {
        Thread.sleep(20L);
      }
    }

    BenchmarkResult res =
        new BenchmarkResult(
            blueYapl.getTotalSelfScored(),
            redAdStar.getTotalSelfScored(),
            blueYapl.getTotalReplans(),
            redAdStar.getTotalReplans(),
            blueYapl.getAvgReplanMicros(),
            redAdStar.getAvgReplanMicros(),
            blueYapl.getTotalDistanceTraveledMeters(),
            redAdStar.getTotalDistanceTraveledMeters(),
            blueYapl.getSwerve().getPose2d().getX(),
            redAdStar.getSwerve().getPose2d().getX());

    System.out.println("=== 20s AUTONOMOUS HEAD-TO-HEAD SUMMARY ===");
    System.out.printf(
        "BLUE (YAPL Theta* + aTTC-CBF) : Scored=%2d FUEL | Replans=%3d | AvgReplan=%7.1f us | Dist=%5.1f m%n",
        res.blueYaplScored(), res.blueYaplReplans(), res.blueAvgReplanUs(), res.blueDistanceM());
    System.out.printf(
        "RED  (PathPlanner LocalADStar): Scored=%2d FUEL | Replans=%3d | AvgReplan=%7.1f us | Dist=%5.1f m%n",
        res.redAdStarScored(), res.redAdStarReplans(), res.redAvgReplanUs(), res.redDistanceM());
    return res;
  }
}
