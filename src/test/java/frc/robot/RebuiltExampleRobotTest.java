// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import yaece.console.PlayMode;
import yaece.season.AllianceSide;
import yaece.season.DefenseStrategyMode;
import yaece.tactics.EncounterIntent;
import yaece.tactics.TacticalRecommendation;

class RebuiltExampleRobotTest {

  @Test
  void fullMatchScoresDuringActiveHubAndAvoidsShootingDuringInactiveHub() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);

    boolean sawInactiveShift = false;
    int scoredDuringInactive = 0;

    for (int tick = 0; tick < 5500; tick++) { // 110 seconds (AUTO + Transition + Shifts 1, 2, 3)
      int before = robot.getTotalSelfScored();
      TacticalRecommendation rec = robot.stepPeriodic(0.02);
      var shift = robot.getShiftSchedule().evaluate(robot.getSimTimeSec());

      if (!shift.ourHubActive()) {
        sawInactiveShift = true;
        if (robot.getTotalSelfScored() > before) {
          scoredDuringInactive++;
        }
        assertFalse(
            rec.intent() == EncounterIntent.SCORE,
            "YAECE must not command SCORE while hub_active is false");
      }
    }

    assertTrue(sawInactiveShift, "Sim should exercise at least one INACTIVE HUB shift");
    assertEquals(0, scoredDuringInactive, "Robot must never shoot into an INACTIVE HUB");
    assertTrue(
        robot.getTotalSelfScored() >= 3,
        "Robot should score initial & gathered FUEL during active windows");
    assertEquals(
        robot.getTotalSelfScored(),
        (int) Math.round(robot.getYaece().getLedger().getSelfScoredPoints()),
        "Ledger self-scored points should match 1 pt/FUEL");
  }

  @Test
  void defenseModeStowsMechanismsAndRespectsG420EndgameTowerZone() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);

    // Advance into Endgame (t = 132s) where Opponent 1 enters Red TOWER G420 zone (x >= 14.90)
    for (int tick = 0; tick < 6600; tick++) {
      robot.stepPeriodic(0.02);
    }

    robot.getYaece().setPlayMode(PlayMode.DEFENSE);
    robot.getYaece().setDefenseStrategyMode(DefenseStrategyMode.HIGHEST_THREAT);

    for (int tick = 0; tick < 200; tick++) { // 4 seconds in Endgame Defense
      TacticalRecommendation rec = robot.stepPeriodic(0.02);
      assertTrue(robot.getMechanism().isStowed(), "Mechanisms should stow during DEFENSE");
      assertTrue(
          rec.intent() == EncounterIntent.DEFEND_INTERCEPT
              || rec.intent() == EncounterIntent.DEFEND_PIN_RETREAT,
          "Expected defensive intent during PlayMode.DEFENSE");

      // G420 opponent_tower_endgame_g420 starts at x = 14.90 m with 0.45 m safety buffer
      assertTrue(
          rec.targetPose3d().getX() < 14.90,
          "Defensive blocking pose must clamp outside opponent's G420 Endgame TOWER zone, got x="
              + rec.targetPose3d().getX());
    }
  }

  @Test
  void driverJoystickOverrideAndCommandsV3FactoriesBuildCleanly() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    robot.stepPeriodic(0.02);

    AtomicBoolean joystickMoved = new AtomicBoolean(false);
    Command encounter = robot.createAutonomousEncounterCommand(joystickMoved::get);
    Command togglePlay = robot.togglePlayModeCommand();
    Command toggleObj = robot.toggleObjectiveCommand();
    Command zoneDef = robot.setDefenseStrategyCommand(DefenseStrategyMode.ZONE_DEFENSE);

    assertEquals("YAECE Autonomous Encounter", encounter.name());
    assertEquals("YAECE Toggle PlayMode", togglePlay.name());
    assertEquals("YAECE Toggle Objective", toggleObj.name());
    assertEquals("YAECE Set Defense Strategy", zoneDef.name());
    assertFalse(joystickMoved.get());
    joystickMoved.set(true);
    assertTrue(joystickMoved.get());
  }

  @Test
  void autoAdaptiveDefenseAdaptsBetweenZoneDefenseAndHighestThreatFromLedger() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    robot.getYaece().setPlayMode(PlayMode.DEFENSE);
    robot.setAutoSyncObservedScores(false);
    robot.getYaece().setDefenseStrategyMode(DefenseStrategyMode.AUTO_ADAPTIVE);

    // Advance to t = 50s with a large alliance lead (+40 pts) -> should pick ZONE_DEFENSE
    for (int i = 0; i < 2500; i++) {
      robot.stepPeriodic(0.02);
    }
    robot.getYaece().getLedger().updateObservedAllianceScore(80.0, 50.0);
    robot.getYaece().getLedger().updateOpponentObservedScore(10.0, 20.0);
    robot.getYaece().getLedger().updateOpponentObservedScore(25.0, 50.0);
    TacticalRecommendation leadingRec = robot.stepPeriodic(0.02);
    assertEquals(
        DefenseStrategyMode.ZONE_DEFENSE,
        leadingRec.activeDefenseStrategy(),
        "AUTO_ADAPTIVE should protect a comfortable lead with ZONE_DEFENSE");

    // Now opponent surges ahead -> should switch to HIGHEST_THREAT
    robot.getYaece().getLedger().updateOpponentObservedScore(115.0, 60.0);
    for (int i = 0; i < 500; i++) {
      robot.stepPeriodic(0.02);
    }
    TacticalRecommendation trailingRec = robot.stepPeriodic(0.02);
    assertEquals(
        DefenseStrategyMode.HIGHEST_THREAT,
        trailingRec.activeDefenseStrategy(),
        "AUTO_ADAPTIVE should switch to HIGHEST_THREAT when trailing");
  }
}
