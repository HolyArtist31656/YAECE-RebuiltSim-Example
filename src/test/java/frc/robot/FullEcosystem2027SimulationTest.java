// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import yaece.season.AllianceSide;
import yapl.core.config.YaplConfigDriftChecker;
import yapl.core.config.YaplUniversalConfig;

/**
 * End-to-end simulation and configuration parity tests exercising 6328 Darwin's universal config,
 * conserved REBUILT FUEL flow (Neutral start, shuttling, Hub chute returns), 6-robot rigid-body
 * separation, zero Hub penetrations, active Shoot-on-the-Move, and the 160-second RebuiltSimRunner.
 */
class FullEcosystem2027SimulationTest {

  @Test
  void deployConfigsMatchDarwinUniversalConfigWithOverridesAndFullShowcasePasses()
      throws Exception {
    Path deployDir = Path.of("src", "main", "deploy");
    FullEcosystem2027Coordinator.EcosystemSummary summary =
        FullEcosystem2027Coordinator.runShowcase(deployDir);

    assertTrue(summary.yagslImportedFieldCount() >= 5);
    assertTrue(summary.configComplete());
    assertTrue(summary.deployConfigsInSync(), "deploy/ GUI configs must match Darwin config");
    assertEquals(3.6, summary.pathPlannerEffectiveMaxVelMps(), 1e-6);
    assertEquals(3.8, summary.blineEffectiveMaxVelMps(), 1e-6);
    assertEquals(68.5, summary.choreoEffectiveMassKg(), 1e-6);
    assertEquals(4.0, summary.yaplEffectiveMaxVelMps(), 1e-6);
    assertEquals(
        List.of("deployIntake", "aimTurret", "spinUpShooter", "fireFuel"),
        summary.firedPathEvents());
    assertTrue(summary.coprocessorHealthyAtStart());
    assertTrue(summary.coprocessorFlaggedStale());
    assertTrue(summary.wave2Summary().filteredClosingVx() < 3.5);
  }

  @Test
  void driftedGuiFilesAcrossPathPlannerBLineAndChoreoAreDetectedAndAutoFixed(
      @TempDir Path tempDeploy) throws Exception {
    Path realDeploy = Path.of("src", "main", "deploy");
    YaplUniversalConfig config = FullEcosystem2027Coordinator.buildUniversalConfig(realDeploy);

    Path pp = tempDeploy.resolve("pathplanner").resolve("settings.json");
    Files.createDirectories(pp.getParent());
    Files.writeString(
        pp,
        "{\"defaultMaxVel\": 9.9, \"pathFolders\": [\"Rebuilt2027Autos\"]}",
        StandardCharsets.UTF_8);

    Path blineCfg = tempDeploy.resolve("autos").resolve("config.json");
    Path blineProj = tempDeploy.resolve("autos").resolve("project.json");
    Files.createDirectories(blineCfg.getParent());
    Files.writeString(
        blineCfg,
        "{\"kinematic_constraints\": {\"default_max_velocity_meters_per_sec\": 9.9}}",
        StandardCharsets.UTF_8);
    Files.writeString(
        blineProj,
        "{\"path_groups\": [\"CenterHubCycle\"], \"robot\": {\"robot_length_meters\": 0.5}}",
        StandardCharsets.UTF_8);

    Path chor = tempDeploy.resolve("choreo").resolve("Rebuilt2027.chor");
    Files.createDirectories(chor.getParent());
    Files.writeString(
        chor,
        "{\"variables\": {\"poses\": {}}, \"config\": {\"mass\": {\"exp\": \"99.0 kg\", \"val\": 99.0}}}",
        StandardCharsets.UTF_8);

    assertFalse(YaplConfigDriftChecker.verifyDeployDirectory(config, tempDeploy).inSync());

    List<Path> fixed = YaplConfigDriftChecker.syncDeployDirectory(config, tempDeploy);
    assertEquals(4, fixed.size());
    assertTrue(YaplConfigDriftChecker.verifyDeployDirectory(config, tempDeploy).inSync());
    assertTrue(Files.readString(pp).contains("Rebuilt2027Autos"));
    assertTrue(Files.readString(blineProj).contains("CenterHubCycle"));
    assertTrue(Files.readString(chor).contains("variables"));
  }

  @Test
  void darwinFullFieldMatchEnforcesPhysicalPresenceConservedFuelFlowAndLiveObservedScores() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    assertTrue(robot.getFieldSim().getFloorFuelCount() >= 90, "Neutral Zone FUEL must be spawned");
    assertEquals(40, robot.getMechanism().getMaxCapacity());
    assertEquals(8, robot.getMechanism().getHeldFuelCount());
    int initialTotalFuel =
        robot.getFieldSim().getTotalConservedFuel(robot.getMechanism().getHeldFuelCount());

    for (int tick = 0; tick < 8000; tick++) {
      robot.stepPeriodic(0.02);
      var p = robot.getSwerve().getPose2d();
      double c = Math.abs(Math.cos(p.getRotation().getRadians()));
      double s = Math.abs(Math.sin(p.getRotation().getRadians()));
      double hx = 0.419 * c + 0.432 * s;
      double hy = 0.419 * s + 0.432 * c;
      assertTrue(
          p.getX() - hx >= -1e-3
              && p.getX() + hx <= 16.541
              && p.getY() - hy >= -1e-3
              && p.getY() + hy <= 8.211,
          "Darwin's rotated 33x34 bumper corners must never poke through field walls");
    }

    int finalTotalFuel =
        robot.getFieldSim().getTotalConservedFuel(robot.getMechanism().getHeldFuelCount());
    assertEquals(
        initialTotalFuel,
        finalTotalFuel,
        "Total FUEL across floor, robots, Outpost reserves, and Hub chutes must be conserved");
    assertEquals(
        0,
        robot.getFieldSim().getStaticObstaclePenetrationCount(),
        "No robot may clip through either Hub, Tower, or Trench wall");
    assertTrue(
        robot.getFieldSim().getMinObservedRobotSpacingMeters() >= 0.85,
        "All 6 robots must maintain physical bumper separation");
    assertTrue(
        robot.getFieldSim().getTotalFuelShuttled() > 0,
        "Robots must shuttle Neutral Zone FUEL back to their Alliance Zone");
    assertTrue(
        robot.getFieldSim().getTotalHubReturnsReleased() > 0,
        "Scored FUEL must re-enter the field through the Hub chute");
    assertTrue(
        robot.getFieldSim().getFuelBounceCount() > 0,
        "Shuttled, Hub-returned, and Outpost FUEL must physically bounce on the field");
    assertTrue(
        robot.getFieldSim().getFuelBallCollisionCount() > 0
            || robot.getFieldSim().getFuelRobotBumpCount() > 0,
        "FUEL must physically bump and scatter off other FUEL and robot bumpers");
    assertTrue(robot.getTotalSelfScored() >= 25, "Darwin should score heavily across Auto+Teleop");
    assertTrue(robot.getSotmShotsFired() > 0, "Darwin must fire actively while moving (SOTM)");
    assertTrue(robot.getFieldSim().getOpponentScoredPoints() > 0, "Opponents must score points");
    assertTrue(
        robot.getYaece().getLedger().getEstimatedAllianceScore() > robot.getTotalSelfScored(),
        "Observed alliance score must include live ally scoring");
  }

  @Test
  void full160SecondRebuiltSimRunnerExecutesCleanlyWithAllLibrariesActive() throws Exception {
    RebuiltSimRunner.main(new String[0]);
  }
}
