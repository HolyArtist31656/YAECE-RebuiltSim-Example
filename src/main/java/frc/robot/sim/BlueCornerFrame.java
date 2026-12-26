// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Converts between the frame of this simulation and the field frame of WPILib 2027.
 *
 * <p>WPILib 2027 puts the origin at the center of the field, with X toward the blue wall. YAECE,
 * YAPS and everything this program publishes use that frame. The simulated match still runs in the
 * 2026 frame: origin in the blue corner, X toward the red wall. YACS uses it too when its configs
 * are built with {@code FieldOrigin.BLUE}.
 *
 * <p>The two frames are half a turn apart, so each conversion is the same in both directions. The
 * method names only say which way a call goes.
 */
public final class BlueCornerFrame {
  /** Field size of the 2026 season file in YAECE. The Hubs are on the center line of this field. */
  public static final double FIELD_LENGTH_M = 16.54;

  public static final double FIELD_WIDTH_M = 8.07;

  private static final Rotation2d HALF_TURN = Rotation2d.fromRadians(Math.PI);
  private static final Rotation3d HALF_TURN_3D = new Rotation3d(0.0, 0.0, Math.PI);

  private BlueCornerFrame() {}

  /** Converts an X position. An X range also swaps its ends. */
  public static double toWpilibX(double x) {
    return FIELD_LENGTH_M / 2.0 - x;
  }

  public static Translation2d toWpilib(Translation2d point) {
    return new Translation2d(toWpilibX(point.getX()), FIELD_WIDTH_M / 2.0 - point.getY());
  }

  public static List<Translation2d> toWpilib(List<Translation2d> points) {
    return points.stream().map(BlueCornerFrame::toWpilib).toList();
  }

  public static Translation3d toWpilib(Translation3d point) {
    return new Translation3d(
        toWpilibX(point.getX()), FIELD_WIDTH_M / 2.0 - point.getY(), point.getZ());
  }

  public static Pose2d toWpilib(Pose2d pose) {
    return new Pose2d(toWpilib(pose.getTranslation()), pose.getRotation().plus(HALF_TURN));
  }

  public static Pose3d toWpilib(Pose3d pose) {
    return new Pose3d(toWpilib(pose.getTranslation()), toWpilib(pose.getRotation()));
  }

  public static Rotation3d toWpilib(Rotation3d rotation) {
    return rotation.rotateBy(HALF_TURN_3D);
  }

  /** Converts a velocity along the axes of the field. */
  public static Translation3d velocityToWpilib(Translation3d velocity) {
    return new Translation3d(-velocity.getX(), -velocity.getY(), velocity.getZ());
  }

  public static Translation2d fromWpilib(Translation2d point) {
    return toWpilib(point);
  }

  public static List<Translation2d> fromWpilib(List<Translation2d> points) {
    return toWpilib(points);
  }

  public static Pose2d fromWpilib(Pose2d pose) {
    return toWpilib(pose);
  }

  public static Pose3d fromWpilib(Pose3d pose) {
    return toWpilib(pose);
  }
}
