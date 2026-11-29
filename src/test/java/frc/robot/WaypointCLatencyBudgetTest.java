// Copyright (c) 2026 Yet Another Encounter Control Engine (YAECE) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import org.junit.jupiter.api.Test;
import yaece.bridges.CoprocessorHealthMonitor;
import yaece.bridges.CoprocessorLinkWatchdog;
import yaece.bridges.CoprocessorWireCodec;

class WaypointCLatencyBudgetTest {

  private static final int WARMUP_ITERS = 4_000;
  private static final int MEASURED_ITERS = 10_000;
  private static final double MAX_P99_MICROS = 500.0;

  @Test
  void hotLoopWireDecodeAndHealthGuardStayUnder500UsP99() {
    double[] rawPieces = {0.0, 1.85, -0.30, 0.06, 0.0, 0.0, 0.785, 0.94, 0.90, 1.0, 1.00};
    double[] rawLidar = {2.40, 0.20, 0.85, 0.92, 1.00};
    double[] rawBearings = {0.08, 2.0, 0.95, 2.45, 1.00};

    CoprocessorHealthMonitor monitor =
        new CoprocessorHealthMonitor(new CoprocessorLinkWatchdog(0.25, 0.20), 0.15, 0.02);

    long seq = 1L;
    double t = 1.02;
    for (int i = 0; i < WARMUP_ITERS; i++) {
      CoprocessorWireCodec.decodePieces6DoF(rawPieces);
      CoprocessorWireCodec.decodeLidarClusters(rawLidar);
      CoprocessorWireCodec.decodeCameraBearings(rawBearings);
      monitor.evaluateFrame(seq++, t - 0.01, t);
      t += 0.004;
    }

    long[] nanos = new long[MEASURED_ITERS];
    for (int i = 0; i < MEASURED_ITERS; i++) {
      long start = System.nanoTime();
      var pieces = CoprocessorWireCodec.decodePieces6DoF(rawPieces);
      var lidar = CoprocessorWireCodec.decodeLidarClusters(rawLidar);
      var bearings = CoprocessorWireCodec.decodeCameraBearings(rawBearings);
      var snap = monitor.evaluateFrame(seq++, t - 0.01, t);
      long elapsed = System.nanoTime() - start;
      nanos[i] = elapsed;
      assertEquals(1, pieces.size());
      assertEquals(1, lidar.size());
      assertEquals(1, bearings.size());
      assertTrue(snap.frameAccepted());
      t += 0.004;
    }

    Arrays.sort(nanos);
    double p99Us = nanos[(int) (MEASURED_ITERS * 0.99)] / 1_000.0;
    assertTrue(
        p99Us < MAX_P99_MICROS,
        "Expected p99 < " + MAX_P99_MICROS + " us, got " + p99Us + " us");
  }
}
