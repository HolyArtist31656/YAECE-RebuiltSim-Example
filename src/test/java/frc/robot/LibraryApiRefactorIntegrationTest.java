// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.sim.RebuiltFieldSimulator;
import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import yacsim.core.physics.FieldOrigin;
import yacsim.core.physics.RobotBoundaryConfig;
import yaece.season.AllianceSide;
import yaece.tactics.EncounterIntent;
import yaece.tactics.MechanismSafetyConfig;
import yaece.tactics.ShuttleStrategyConfig;
import yaece.tactics.TacticalCycleArbiter;

/**
 * Verifies that {@link RebuiltRobotContainer} and {@link RebuiltFieldSimulator} delegate cleanly to
 * the merged YAPL #28, YACS #25, and YAECE #26 library APIs while preserving match invariants.
 */
class LibraryApiRefactorIntegrationTest {

  @Test
  void containerAndSimulatorWireMergedLibraryApisAndSoftYieldCbf() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    RebuiltFieldSimulator fieldSim = robot.getFieldSim();

    assertNotNull(robot.getCycleArbiter(), "YAECE TacticalCycleArbiter must be wired");
    assertNotNull(robot.getShuttleStrategyConfig(), "YAECE ShuttleStrategyConfig must be wired");
    assertNotNull(robot.getMechanismSafetyConfig(), "YAECE MechanismSafetyConfig must be wired");
    assertNotNull(robot.getDynamicAvoidanceConfig(), "YAPL DynamicAvoidanceConfig must be wired");
    assertTrue(
        robot.getAttcCbfFilter().getPushThroughSlackMps() > 0.0,
        "YAPL AttcCbfSafetyFilter must use soft-yield push-through slack");
    assertTrue(
        robot.getAttcCbfFilter().getTangentialSlideWeight() > 0.0,
        "YAPL AttcCbfSafetyFilter must use soft-yield tangential slide weight");

    assertNotNull(fieldSim.getArenaPhysicsSim(), "YACS GamePieceArenaPhysicsSim must be wired");
    assertNotNull(fieldSim.getRobotBoundaryConfig(), "YACS RobotBoundaryConfig must be wired");
    assertNotNull(fieldSim.getIntakeFootprintConfig(), "YACS IntakeFootprintConfig must be wired");
  }

  @Test
  void arenaPhysicsConservesFuelAndSeparatesAllSixRobotsDuringMatchSlice() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    RebuiltFieldSimulator fieldSim = robot.getFieldSim();
    int initialConserved = fieldSim.getTotalConservedFuel(robot.getMechanism().getHeldFuelCount());

    for (int tick = 0; tick < 3000; tick++) { // 60 seconds covering Auto + Transition + Shift 1
      robot.stepPeriodic(0.02);
    }

    int finalConserved = fieldSim.getTotalConservedFuel(robot.getMechanism().getHeldFuelCount());
    assertEquals(initialConserved, finalConserved, "Total FUEL must remain strictly conserved");
    assertEquals(
        0,
        fieldSim.getStaticObstaclePenetrationCount(),
        "Zero static obstacle penetrations allowed across all 6 robots");
    assertTrue(
        fieldSim.getMinObservedRobotSpacingMeters() >= 0.85,
        "All 6 robots must maintain >= 0.85 m pairwise separation");
    assertTrue(
        fieldSim.getFuelBounceCount() > 0 || fieldSim.getFuelRobotBumpCount() > 0,
        "YACS GamePieceArenaPhysicsSim must step live 3D bounces and robot-ball interactions");
  }

  @Test
  void seededFuzzCycleArbiterMechanismSafetyAndWallClampStayValid() {
    SplittableRandom rng = new SplittableRandom(20270014L);
    TacticalCycleArbiter arbiter = new TacticalCycleArbiter();
    ShuttleStrategyConfig shuttleCfg = ShuttleStrategyConfig.defaults();
    MechanismSafetyConfig safetyCfg = MechanismSafetyConfig.defaults();
    RobotBoundaryConfig boundaryCfg =
        RobotBoundaryConfig.builder().fieldOrigin(FieldOrigin.BLUE).build();

    for (int i = 0; i < 200; i++) {
      boolean siteActive = rng.nextBoolean();
      double windowRemaining = rng.nextDouble(0.0, 25.0);
      double matchRemaining = rng.nextDouble(0.0, 140.0);
      int held = rng.nextInt(0, 41);

      EncounterIntent intent =
          arbiter.evaluateCycleIntent(siteActive, windowRemaining, matchRemaining, held, 40);
      assertTrue(
          intent == EncounterIntent.GATHER
              || intent == EncounterIntent.SCORE
              || intent == EncounterIntent.SHUTTLE,
          "TacticalCycleArbiter must return a valid offensive cycle intent");

      boolean shuttleAllowed = shuttleCfg.isShuttlingAllowed(siteActive, windowRemaining);
      if (siteActive || windowRemaining <= shuttleCfg.inactivePreloadLeadSec()) {
        assertFalse(
            shuttleAllowed,
            "ShuttleStrategyConfig must block shuttling when active or in preload lead window");
      }

      double rx = rng.nextDouble(-1.0, RebuiltFieldSimulator.FIELD_LENGTH_M + 1.0);
      double ry = rng.nextDouble(-1.0, RebuiltFieldSimulator.FIELD_WIDTH_M + 1.0);
      double heading = rng.nextDouble(-Math.PI, Math.PI);
      double ext = rng.nextDouble(0.0, 0.30);
      Translation2d clamped = boundaryCfg.clampInsideWalls(new Translation2d(rx, ry), heading, ext);
      assertTrue(Double.isFinite(clamped.getX()) && Double.isFinite(clamped.getY()));
      assertTrue(
          clamped.getX() >= 0.0 && clamped.getX() <= RebuiltFieldSimulator.FIELD_LENGTH_M,
          "Clamped X must stay inside field length");
      assertTrue(
          clamped.getY() >= 0.0 && clamped.getY() <= RebuiltFieldSimulator.FIELD_WIDTH_M,
          "Clamped Y must stay inside field width");

      Pose2d egoPose = new Pose2d(clamped, Rotation2d.fromRadians(heading));
      Translation2d other =
          new Translation2d(
              rng.nextDouble(0.0, RebuiltFieldSimulator.FIELD_LENGTH_M),
              rng.nextDouble(0.0, RebuiltFieldSimulator.FIELD_WIDTH_M));
      // Verify threat detector runs cleanly without throwing on arbitrary poses
      safetyCfg.isIntakeThreatened(egoPose, List.of(other));
    }
  }
}
