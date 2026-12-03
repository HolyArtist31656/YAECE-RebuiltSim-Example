// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class AutoHeadToHeadComparisonTest {

  @Test
  void twentySecondAutoHeadToHeadRunsYaplBlueAgainstPathPlannerLocalAdStarRed() throws Exception {
    AutoHeadToHeadRunner.BenchmarkResult res = AutoHeadToHeadRunner.run(false, false);

    assertTrue(res.blueYaplScored() > 0, "Blue (YAPL) should score FUEL in 20s Auto");
    assertTrue(
        res.redAdStarScored() > 0, "Red (PathPlanner LocalADStar) should score FUEL in 20s Auto");
    assertTrue(res.blueYaplReplans() > 0, "Blue (YAPL) should execute path replans");
    assertTrue(
        res.redAdStarReplans() > 0, "Red (PathPlanner LocalADStar) should execute AD* replans");
    assertTrue(res.blueFinalX() <= 8.27, "Blue must stay on own side of midline in Auto");
    assertTrue(res.redFinalX() >= 8.27, "Red must stay on own side of midline in Auto");
  }
}
