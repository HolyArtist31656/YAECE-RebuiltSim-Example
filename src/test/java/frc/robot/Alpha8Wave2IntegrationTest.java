// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaece.strategy.AmplifyWindowScheduler;

class Alpha8Wave2IntegrationTest {

  @Test
  void wave2PipelineIntegratesYacsYaplAndYaeceEndToEnd() {
    Alpha8Wave2Coordinator.Wave2Summary summary = Alpha8Wave2Coordinator.runEndToEndVerification();
    assertEquals(4, summary.chosenSlot());
    assertEquals(AmplifyWindowScheduler.Action.TRIGGER_AMPLIFY_NOW, summary.amplifyAction());
    assertTrue(summary.climbNowAtEndgame());
    assertTrue(summary.leadRpWeight() > 10.0);
    assertTrue(summary.trackedDegradedCycleSec() > 6.5);
    assertEquals("FEED_NEUTRAL", summary.allyAssignedTask());
    assertEquals(1, summary.centerDefenders());
    assertTrue(summary.filteredClosingVx() < 3.5);
  }
}
