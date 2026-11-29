// Copyright (c) 2026 Yet Another Encounter Control Engine (YAECE) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.benchmarks;

import java.util.List;
import java.util.concurrent.TimeUnit;
import org.openjdk.jmh.annotations.Benchmark;
import org.openjdk.jmh.annotations.BenchmarkMode;
import org.openjdk.jmh.annotations.Fork;
import org.openjdk.jmh.annotations.Level;
import org.openjdk.jmh.annotations.Measurement;
import org.openjdk.jmh.annotations.Mode;
import org.openjdk.jmh.annotations.OutputTimeUnit;
import org.openjdk.jmh.annotations.Scope;
import org.openjdk.jmh.annotations.Setup;
import org.openjdk.jmh.annotations.State;
import org.openjdk.jmh.annotations.Warmup;
import yaece.bridges.CoprocessorHealthMonitor;
import yaece.bridges.CoprocessorLinkWatchdog;
import yaece.bridges.CoprocessorWireCodec;
import yaece.perception.CameraBumperBearing;
import yaece.perception.GamePieceObservation6DoF;
import yaece.perception.LidarCluster;

/**
 * Waypoint C JMH microbenchmark suite measuring latency and GC allocation rate ({@code -prof gc})
 * for 50 to 250 Hz hot-loop perception wire codecs and watchdog evaluation under G1GC vs. ZGC with
 * JEP 519 ({@code -XX:+UseCompactObjectHeaders}).
 */
@BenchmarkMode(Mode.AverageTime)
@OutputTimeUnit(TimeUnit.MICROSECONDS)
@Warmup(iterations = 3, time = 1, timeUnit = TimeUnit.SECONDS)
@Measurement(iterations = 5, time = 1, timeUnit = TimeUnit.SECONDS)
@Fork(1)
@State(Scope.Thread)
public class WaypointCHotLoopBenchmark {

  private double[] rawPieces;
  private double[] rawLidar;
  private double[] rawBearings;
  private CoprocessorHealthMonitor healthMonitor;
  private long seq = 1L;
  private double nowSec = 10.0;

  @Setup(Level.Trial)
  public void setup() {
    rawPieces =
        new double[] {
          0.0, 1.85, -0.30, 0.06, 0.0, 0.0, 0.785, 0.94, 0.90, 1.0, 9.99,
          0.0, 3.10, 0.45, 0.06, 0.0, 0.0, 0.250, 0.91, 0.88, 1.0, 9.99
        };
    rawLidar = new double[] {2.40, 0.20, 0.85, 0.92, 9.99, 4.15, -1.10, 0.82, 0.89, 9.99};
    rawBearings = new double[] {0.08, 2.0, 0.95, 2.45, 9.99, -0.26, 1.0, 0.91, 4.20, 9.99};
    healthMonitor =
        new CoprocessorHealthMonitor(new CoprocessorLinkWatchdog(0.25, 0.20), 0.15, 0.02);
  }

  @Benchmark
  public List<GamePieceObservation6DoF> decodePieces6DoF() {
    return CoprocessorWireCodec.decodePieces6DoF(rawPieces);
  }

  @Benchmark
  public List<LidarCluster> decodeLidarClusters() {
    return CoprocessorWireCodec.decodeLidarClusters(rawLidar);
  }

  @Benchmark
  public List<CameraBumperBearing> decodeCameraBearings() {
    return CoprocessorWireCodec.decodeCameraBearings(rawBearings);
  }

  @Benchmark
  public CoprocessorHealthMonitor.HealthSnapshot evaluateCoprocessorHeartbeat() {
    nowSec += 0.004;
    return healthMonitor.evaluateFrame(seq++, nowSec - 0.008, nowSec);
  }
}
