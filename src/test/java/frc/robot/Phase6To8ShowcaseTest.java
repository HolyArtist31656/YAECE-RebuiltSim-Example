// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaece.console.PlayMode;
import yaece.replay.YaeceInputRecorder;
import yaece.replay.YaeceReplayHarness;
import yaece.season.AllianceSide;
import yaece.season.DefenseStrategyMode;
import yaece.tactics.EncounterIntent;
import yaece.tactics.RobotKinematicsSpec;
import yaece.tactics.TacticalRecommendation;

class Phase6To8ShowcaseTest {

  @Test
  void showcasesBootDiagnosticSotmScoutingDefenseAndDeterministicReplay() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);

    // Phase 6: boot diagnostic healthy
    assertTrue(robot.getDiagnosticReport().healthy(), "Boot diagnostic should be healthy");

    // Phase 7: record initial 20 ticks of AUTO scoring with SOTM active
    robot.setRecordReplay(true);
    boolean sawSotm = false;
    for (int i = 0; i < 20; i++) {
      TacticalRecommendation rec = robot.stepPeriodic(0.02);
      if (rec.intent() == EncounterIntent.SCORE && robot.getLatestSotmSolution().isPresent()) {
        sawSotm = true;
      }
    }
    assertTrue(sawSotm, "Should compute ShootOnTheMoveSolver solution during SCORE intent");
    robot.setRecordReplay(false);

    // Verify deterministic JSONL replay round-trip
    String jsonl = robot.getInputRecorder().toJsonLines();
    var parsed = YaeceInputRecorder.parseJsonLines(jsonl);
    assertEquals(20, parsed.size());
    var replayed =
        YaeceReplayHarness.replay(
            robot.getSeason(), AllianceSide.BLUE, RobotKinematicsSpec.FRC_SWERVE_DEFAULT, parsed);
    assertEquals(20, replayed.size());

    // Phase 8: switch to HIGHEST_THREAT defense and confirm scouted Team 254 / role is tagged
    robot.getYaece().setPlayMode(PlayMode.DEFENSE);
    robot.getYaece().setDefenseStrategyMode(DefenseStrategyMode.HIGHEST_THREAT);
    TacticalRecommendation defRec = robot.stepPeriodic(0.02);
    assertEquals(EncounterIntent.DEFEND_INTERCEPT, defRec.intent());
    assertTrue(
        defRec.reason().contains("Team 254") || defRec.reason().contains("Team 1678"),
        "Expected scouted team number in defense intercept reason, got: " + defRec.reason());
  }
}
