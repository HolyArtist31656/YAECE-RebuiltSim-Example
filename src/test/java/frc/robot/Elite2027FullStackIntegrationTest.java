// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Elite2027FullStackDemo.EliteCycleSummary;
import org.junit.jupiter.api.Test;
import yaece.bridges.CoprocessorLinkWatchdog.LinkState;
import yaece.world.ShadowPoseComparator.HealthLevel;

final class Elite2027FullStackIntegrationTest {

  @Test
  void runsAllSevenAlpha5EliteFeaturesEndToEnd() {
    Elite2027FullStackDemo demo = new Elite2027FullStackDemo();
    EliteCycleSummary s = demo.runDemoCycle();

    assertTrue(s.bootOffsetsValid());
    assertEquals(HealthLevel.WARN, s.shadowCameraHealth());
    assertTrue(s.pickupAcceptedFresh());
    assertTrue(s.pickupRejectedStale());
    assertEquals(LinkState.DEGRADED, s.watchdogDegradedState());
    assertEquals(LinkState.LOCAL_FAILSAFE, s.watchdogTimeoutState());
    assertTrue(s.pathCacheHitSameEpoch());
    assertTrue(s.pathCacheClearedOnNewEpoch());
    assertTrue(s.cornerMaxSpeedMps() > 0.0 && s.cornerMaxSpeedMps() < 4.5 * 0.9);
    assertTrue(s.accelLimitedVxMps() > 0.0 && s.accelLimitedVxMps() < 0.5);
    assertEquals(0.0, s.xLockVxMps(), 1e-9);
    assertTrue(s.robustShotFound());
    assertEquals(14.0 * 0.95, s.trimmedExitSpeedMps(), 1e-9);
    assertEquals(0.80 / 0.95, s.trimmedTimeOfFlightSec(), 1e-9);
  }
}
