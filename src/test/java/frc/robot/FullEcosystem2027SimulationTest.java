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
import yapl.core.config.YaplConfigDriftChecker;
import yapl.core.config.YaplUniversalConfig;

/**
 * End-to-end simulation and configuration parity tests exercising YAPL universal config (YAGSL
 * import + per-library overrides + 3-tool GUI verify/auto-fix + YaplPathEvent triggers), YACS
 * degradation simulation, YAECE strategy + CoprocessorHealthMonitor, and the full 160-second
 * RebuiltSimRunner match loop.
 */
class FullEcosystem2027SimulationTest {

  @Test
  void deployConfigsMatchUniversalConfigWithPerLibraryOverridesAndFullShowcasePasses()
      throws Exception {
    Path deployDir = Path.of("src", "main", "deploy");
    FullEcosystem2027Coordinator.EcosystemSummary summary =
        FullEcosystem2027Coordinator.runShowcase(deployDir);

    assertTrue(summary.yagslImportedFieldCount() >= 5);
    assertTrue(summary.configComplete());
    assertTrue(summary.deployConfigsInSync(), "deploy/ GUI configs must match universal config");
    assertEquals(3.6, summary.pathPlannerEffectiveMaxVelMps(), 1e-6);
    assertEquals(3.8, summary.blineEffectiveMaxVelMps(), 1e-6);
    assertEquals(59.0, summary.choreoEffectiveMassKg(), 1e-6);
    assertEquals(4.5, summary.yaplEffectiveMaxVelMps(), 1e-6);
    assertEquals(
        List.of("deployIntake", "spinUpShooter", "aimTurret", "fireFuel"),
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

    // Seed drifted PathPlanner, BLine (config.json + project.json), and Choreo files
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
  void full160SecondRebuiltSimRunnerExecutesCleanlyWithAllLibrariesActive() throws Exception {
    RebuiltSimRunner.main(new String[0]);
  }
}
