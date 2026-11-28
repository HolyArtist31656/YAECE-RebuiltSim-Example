// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.sim.YacSim3dVisualizer;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import yaece.ledger.OptimizationObjective;
import yaece.season.AllianceSide;
import yaece.tactics.TacticalRecommendation;

class YacSim3dIntegrationTest {
  @Test
  void yaeceRebuiltDrivesYacSim3dCadAndRk4BallisticsHeadlessly() throws Exception {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    robot.getYaece().setOptimizationObjective(OptimizationObjective.RANKING_POINTS);

    Path assetsDir = Path.of("src", "main", "deploy", "yacsim", "rebuilt3d");
    try (YacSim3dVisualizer yacSim = new YacSim3dVisualizer(assetsDir, false)) {
      double dt = 0.02;
      // Run full 160-second (8,000-tick) match of YAECE + YACSim 3D + RK4 ballistics
      for (int tick = 1; tick <= 8000; tick++) {
        TacticalRecommendation rec = robot.stepPeriodic(dt);
        yacSim.step(
            dt,
            robot.getSwerve().getPose2d(),
            rec,
            robot.getLatestSotmSolution(),
            robot.getTotalSelfScored());
      }
      yacSim.flushAirborneProjectiles(dt, 1.5);

      // 4 swerve forks + 4 wheels + Turret + Hood = 10 articulated 3D poses
      assertEquals(10, yacSim.getCadSimulator().getLatestComponentPoses().length);
      assertTrue(yacSim.getCadSimulator().getLatestSimTruthPose3d().isPresent());
      assertTrue(
          yacSim.getShotsLaunched() > 0,
          "YAECE scoring should trigger RK4 3D projectile launches in YACSim");
      assertEquals(
          yacSim.getShotsLaunched(),
          yacSim.getBallisticsSim().getScoredCount(),
          "Every RK4-solved Fuel shot should land cleanly inside the 3D Blue Hub target");
      assertEquals(0, yacSim.getCollisionTicks(), "Zero CAD self-collision ticks expected");
    }
  }
}
