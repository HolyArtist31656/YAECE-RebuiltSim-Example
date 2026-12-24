// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.sim.BlueCornerFrame;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yaece.season.AllianceSide;
import yaece.season.SeasonConfig;

class BlueCornerFrameTest {
  @Test
  void blueCornerIsAtPositiveXAndPositiveY() {
    Pose2d corner = BlueCornerFrame.toWpilib(new Pose2d());
    assertEquals(8.27, corner.getX(), 1e-9);
    assertEquals(4.035, corner.getY(), 1e-9);
    assertEquals(-1.0, corner.getRotation().getCos(), 1e-9);
  }

  @Test
  void conversionBackGivesTheSamePose() {
    Pose2d pose = new Pose2d(2.2, 4.0, Rotation2d.fromDegrees(35.0));
    Pose2d back = BlueCornerFrame.fromWpilib(BlueCornerFrame.toWpilib(pose));
    assertEquals(0.0, pose.getTranslation().getDistance(back.getTranslation()), 1e-9);
    assertEquals(35.0, back.getRotation().getDegrees(), 1e-9);

    Pose3d converted = BlueCornerFrame.toWpilib(new Pose3d(pose));
    assertEquals(-145.0, converted.toPose2d().getRotation().getDegrees(), 1e-9);
  }

  @Test
  void velocityPointsAtTheSameWall() {
    Translation3d toRedWall = BlueCornerFrame.velocityToWpilib(new Translation3d(3.0, 1.0, 2.0));
    assertEquals(new Translation3d(-3.0, -1.0, 2.0), toRedWall);
  }

  @Test
  void frameMatchesTheSeasonFileThatYaeceLoads() {
    SeasonConfig season =
        SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json");
    assertEquals(BlueCornerFrame.FIELD_LENGTH_M, season.fieldLengthMeters(), 1e-9);
    assertEquals(BlueCornerFrame.FIELD_WIDTH_M, season.fieldWidthMeters(), 1e-9);
  }

  @Test
  void yaeceSeesOurRobotOnTheBlueSide() {
    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false);
    robot.stepPeriodic(0.02);
    Translation2d ego = robot.getYaece().getWorldSnapshot().egoPose3d().toPose2d().getTranslation();
    assertTrue(ego.getX() > 5.5 && Math.abs(ego.getY()) < 0.5, "YAECE has our robot at " + ego);
  }
}
