// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.SimSwerveSubsystem;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class ExampleAuditFixesNov29Test {

  @Test
  void simSwerveIsAtPoseRequiresHeadingAlignment() {
    SimSwerveSubsystem swerve = new SimSwerveSubsystem(new Pose2d(2.0, 2.0, new Rotation2d()));
    assertFalse(swerve.isAtPose(new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(180.0))));
    assertTrue(swerve.isAtPose(new Pose2d(2.02, 2.01, Rotation2d.fromDegrees(1.5))));
  }
}
