// Copyright (c) 2026 Yet Another Encounter Control Engine (YAECE) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.Iterator;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.IntegerSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.util.datalog.DataLogReader;
import org.wpilib.util.datalog.DataLogRecord;
import yaece.bridges.CoprocessorHealthMonitor;
import yaece.bridges.CoprocessorLinkWatchdog;
import yaece.bridges.CoprocessorWireCodec;

class WaypointCHilLoopbackAndWpilogTest {

  private static final int MATCH_TICKS_50HZ = 8_000; // 160 s full FRC match

  @Test
  void nt4PerceptionLoopbackEnforcesProtocolVersionWatchdogAndDropoutRecovery() {
    NetworkTableInstance inst = NetworkTableInstance.create();
    try {
      NetworkTable table = inst.getTable("yaece/perception");
      IntegerPublisher verPub = table.getIntegerTopic("protocolVersion").publish();
      IntegerPublisher seqPub = table.getIntegerTopic("heartbeatSeq").publish();
      DoubleArrayPublisher piecesPub = table.getDoubleArrayTopic("pieces6dof").publish();
      DoubleArrayPublisher lidarPub = table.getDoubleArrayTopic("lidarClusters").publish();
      DoubleArrayPublisher bearingsPub = table.getDoubleArrayTopic("cameraBearings").publish();

      IntegerSubscriber verSub = table.getIntegerTopic("protocolVersion").subscribe(-1);
      IntegerSubscriber seqSub = table.getIntegerTopic("heartbeatSeq").subscribe(0);
      DoubleArraySubscriber piecesSub =
          table.getDoubleArrayTopic("pieces6dof").subscribe(new double[0]);
      DoubleArraySubscriber lidarSub =
          table.getDoubleArrayTopic("lidarClusters").subscribe(new double[0]);
      DoubleArraySubscriber bearingsSub =
          table.getDoubleArrayTopic("cameraBearings").subscribe(new double[0]);

      verPub.set(CoprocessorWireCodec.PROTOCOL_VERSION);
      seqPub.set(1L);
      piecesPub.set(new double[] {0.0, 2.1, -0.4, 0.06, 0.0, 0.0, 0.5, 0.95, 0.9, 1.0, 1.00});
      lidarPub.set(new double[] {2.5, 0.15, 0.85, 0.93, 1.00});
      bearingsPub.set(new double[] {0.06, 2.0, 0.94, 2.52, 1.00});
      inst.flush();

      assertEquals(CoprocessorWireCodec.PROTOCOL_VERSION, verSub.get());
      assertEquals(1, CoprocessorWireCodec.decodePieces6DoF(piecesSub.get()).size());
      assertEquals(1, CoprocessorWireCodec.decodeLidarClusters(lidarSub.get()).size());
      assertEquals(1, CoprocessorWireCodec.decodeCameraBearings(bearingsSub.get()).size());

      CoprocessorHealthMonitor monitor =
          new CoprocessorHealthMonitor(new CoprocessorLinkWatchdog(0.25, 0.20), 0.15, 0.02);

      var healthy = monitor.evaluateFrame(seqSub.get(), 1.00, 1.02);
      assertTrue(healthy.frameAccepted());

      // Simulate coprocessor network dropout > 0.25 s.
      var lost = monitor.pollWithoutFrame(1.40);
      assertFalse(lost.frameAccepted());
      assertNotEquals(healthy.linkState(), lost.linkState());

      // Recover with fresh frame after link comes back.
      seqPub.set(2L);
      inst.flush();
      var recovered = monitor.evaluateFrame(seqSub.get(), 1.44, 1.46);
      assertTrue(recovered.frameAccepted());
      assertEquals(healthy.linkState(), recovered.linkState());
    } finally {
      inst.close();
    }
  }

  @Test
  void full160sHilSoakWpilogBufferIsMonotonicFiniteAndReadableByDataLogReader() throws IOException {
    byte[] wpilogBytes = build160sSoakWpilog();
    DataLogReader reader = new DataLogReader(ByteBuffer.wrap(wpilogBytes));
    assertTrue(reader.isValid(), "Generated WPILOG header must be valid");

    int dataRecords = 0;
    long prevTimestamp = -1L;
    Iterator<DataLogRecord> it = reader.iterator();
    while (it.hasNext()) {
      DataLogRecord rec = it.next();
      if (rec.isControl()) {
        continue;
      }
      long ts = rec.getTimestamp();
      assertTrue(ts > prevTimestamp, "Timestamps must be strictly increasing");
      prevTimestamp = ts;
      double val = rec.getDouble();
      assertTrue(Double.isFinite(val), "Telemetry values must be finite");
      dataRecords++;
    }
    assertEquals(MATCH_TICKS_50HZ, dataRecords);
  }

  private static byte[] build160sSoakWpilog() throws IOException {
    ByteArrayOutputStream out = new ByteArrayOutputStream(MATCH_TICKS_50HZ * 24);
    out.write("WPILOG".getBytes(StandardCharsets.US_ASCII));
    out.write(new byte[] {0x00, 0x01}); // version 1.0 (little-endian)
    writeInt32LE(out, 0); // extra header length = 0

    // Control record: start entry 1 ("yaece/hil/clockSkewSec", type "double").
    ByteArrayOutputStream startPayload = new ByteArrayOutputStream();
    startPayload.write(0); // start control type
    writeInt32LE(startPayload, 1); // entry ID = 1
    writeLengthPrefixedUtf8(startPayload, "yaece/hil/clockSkewSec");
    writeLengthPrefixedUtf8(startPayload, "double");
    writeLengthPrefixedUtf8(startPayload, "");
    writeRecord(out, 0, 0L, startPayload.toByteArray());

    CoprocessorHealthMonitor monitor =
        new CoprocessorHealthMonitor(new CoprocessorLinkWatchdog(0.25, 0.20), 0.15, 0.02);
    for (int tick = 0; tick < MATCH_TICKS_50HZ; tick++) {
      long tsMicros = (tick + 1L) * 20_000L;
      double nowSec = tsMicros * 1e-6;
      var snap = monitor.evaluateFrame(tick + 1L, nowSec - 0.012, nowSec);
      ByteBuffer dbl = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN);
      dbl.putDouble(snap.clockSkewSec());
      writeRecord(out, 1, tsMicros, dbl.array());
    }
    return out.toByteArray();
  }

  private static void writeRecord(
      ByteArrayOutputStream out, int entryId, long timestampUs, byte[] payload) {
    // Header bitfield: entry=4B (3), size=4B (3<<2), timestamp=8B (7<<4) -> 0x7F.
    out.write(0x7F);
    writeInt32LE(out, entryId);
    writeInt32LE(out, payload.length);
    writeInt64LE(out, timestampUs);
    out.writeBytes(payload);
  }

  private static void writeLengthPrefixedUtf8(ByteArrayOutputStream out, String text) {
    byte[] bytes = text.getBytes(StandardCharsets.UTF_8);
    writeInt32LE(out, bytes.length);
    out.writeBytes(bytes);
  }

  private static void writeInt32LE(ByteArrayOutputStream out, int v) {
    out.write(v & 0xFF);
    out.write((v >>> 8) & 0xFF);
    out.write((v >>> 16) & 0xFF);
    out.write((v >>> 24) & 0xFF);
  }

  private static void writeInt64LE(ByteArrayOutputStream out, long v) {
    for (int i = 0; i < 8; i++) {
      out.write((int) ((v >>> (i * 8)) & 0xFFL));
    }
  }
}
