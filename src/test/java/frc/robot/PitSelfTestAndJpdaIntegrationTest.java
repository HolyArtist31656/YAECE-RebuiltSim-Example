// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import yaece.world.JpdaTrackAssociator;
import yaece.world.JpdaTrackAssociator.AssociationWeights;
import yaece.world.PitActuationSelfTest;
import yaece.world.PitActuationSelfTest.BatteryLoadPulse;
import yaece.world.PitActuationSelfTest.MechanismSample;
import yaece.world.PitActuationSelfTest.Report;
import yaece.world.PitActuationSelfTest.Severity;

final class PitSelfTestAndJpdaIntegrationTest {

  @Test
  void pitActuationSelfTestAndJpdaRunCleanlyInFullExampleStack() {
    Report pitReport =
        PitActuationSelfTest.evaluate(
            List.of(
                new MechanismSample("DriveFL", 0.20, 1.5, 0.5, 15.0, 40.0),
                new MechanismSample("ShooterHood", 0.15, 0.4, 0.1, 6.0, 20.0)),
            new BatteryLoadPulse(12.7, 11.8, 60.0));
    assertEquals(Severity.PASS, pitReport.overall());
    assertTrue(pitReport.isPitReady());

    JpdaTrackAssociator jpda = new JpdaTrackAssociator(0.25, 3.0, 0.05);
    AssociationWeights weights =
        jpda.associate(
            List.of(new Translation2d(4.0, 3.0), new Translation2d(4.15, 3.0)),
            List.of(new Translation2d(4.02, 3.0), new Translation2d(4.14, 3.0)));
    assertTrue(weights.trackToDetection()[0][0] > weights.trackToDetection()[0][1]);
    assertTrue(weights.trackToDetection()[1][1] > weights.trackToDetection()[1][0]);
  }
}
