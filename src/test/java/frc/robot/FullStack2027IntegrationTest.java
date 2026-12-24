// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.FullStack2027Coordinator.FullStackCycleReport;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yaece.season.SeasonConfig;
import yapl.core.MotionController.MotionState;

final class FullStack2027IntegrationTest {

  @Test
  void runsEndToEndYaplYacsYaeceCycleWithFovClearingAndDynamicShotGate() {
    SeasonConfig season =
        SeasonConfig.fromClasspathResource("/yaece/seasons/sample_2027_template.json");
    String navGridJson =
        """
        {
          "field_size": { "x": 16.54, "y": 8.21 },
          "nodeSizeMeters": 0.25,
          "obstacles": [
            { "minX": 4.2, "minY": 3.0, "maxX": 5.2, "maxY": 5.2, "inflationMeters": 0.45 }
          ]
        }
        """;

    FullStack2027Coordinator coordinator = new FullStack2027Coordinator(season, navGridJson);
    assertTrue(coordinator.getScoutingRegistry().getMatchRoster().isPresent());

    Pose2d start = new Pose2d(6.27, 0.005, Rotation2d.k180deg);
    Pose2d goal = new Pose2d(-0.23, 0.005, Rotation2d.fromDegrees(-165.0));
    FullStackCycleReport report = coordinator.runAutonomousCycle(start, goal);

    assertEquals(MotionState.ARRIVED, report.finalMotionState());
    assertTrue(report.finalPose().getTranslation().getDistance(goal.getTranslation()) < 0.15);
    assertTrue(report.physicsValidation().feasible(), report.physicsValidation().summary());
    assertEquals(0, report.remainingTrackedPieces());
    assertTrue(report.shotGateReadyBeforeBump());
    assertTrue(report.shotGateBlockedDuringPostBumpHold());
  }
}
