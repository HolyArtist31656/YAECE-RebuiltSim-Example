// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaece.world.TrackedRobotHealthStatus;

class Alpha8Wave1IntegrationTest {

  @Test
  void wave1PipelineIntegratesYacsYaplAndYaeceEndToEnd() {
    Alpha8Wave1Coordinator.Wave1Summary summary = Alpha8Wave1Coordinator.runEndToEndVerification();
    assertTrue(summary.yaplConfigValid());
    assertTrue(summary.genericPathImported());
    assertEquals(3, summary.resolvedOpponentCount());
    assertTrue(summary.shrunkenOpponentEpa() > 64.0 && summary.shrunkenOpponentEpa() < 72.0);
    assertEquals(TrackedRobotHealthStatus.DISCONNECTED_AUTO, summary.detectedStatus());
    assertEquals(0.0, summary.defenseValueAfterDisable(), 1e-12);
    assertTrue(summary.deadRobotCellBlocked());
  }
}
