// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.subsystems;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Lightweight kinematic swerve chassis model for desktop simulation of YAECE encounters.
 *
 * <p>Exposes {@link #driveToPose(Pose2d)} as a native WPILib 2027 Commands v3 coroutine and tracks
 * live field-frame chassis velocity for {@code ShootOnTheMoveSolver} and {@code
 * PolarAutoAlignController}.
 */
public final class SimSwerveSubsystem {
  private static final double MAX_LINEAR_MPS = 4.6;
  private static final double MAX_ANGULAR_RAD_PER_SEC = 7.0;
  private static final double POSITION_TOLERANCE_M = 0.12;
  private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0);

  private Pose2d pose;
  private Pose2d activeSetpoint;
  private double vxFieldMps = 0.0;
  private double vyFieldMps = 0.0;
  private double omegaRadPerSec = 0.0;

  public SimSwerveSubsystem(Pose2d initialPose) {
    this.pose = initialPose;
    this.activeSetpoint = initialPose;
  }

  public Pose2d getPose2d() {
    return pose;
  }

  public Pose3d getPose3d() {
    return new Pose3d(
        new Translation3d(pose.getX(), pose.getY(), 0.0),
        new Rotation3d(0.0, 0.0, pose.getRotation().getRadians()));
  }

  public Pose2d getActiveSetpoint() {
    return activeSetpoint;
  }

  public double getVxFieldMps() {
    return vxFieldMps;
  }

  public double getVyFieldMps() {
    return vyFieldMps;
  }

  public double getOmegaRadPerSec() {
    return omegaRadPerSec;
  }

  public void setTargetPose(Pose2d target) {
    this.activeSetpoint = target;
  }

  /** Steps the simulated chassis toward {@link #activeSetpoint} by {@code dtSec}. */
  public void step(double dtSec) {
    if (activeSetpoint == null || dtSec <= 0.0) {
      vxFieldMps = 0.0;
      vyFieldMps = 0.0;
      omegaRadPerSec = 0.0;
      return;
    }
    double dx = activeSetpoint.getX() - pose.getX();
    double dy = activeSetpoint.getY() - pose.getY();
    double dist = Math.hypot(dx, dy);

    double nx = pose.getX();
    double ny = pose.getY();
    if (dist > 1e-4) {
      double stepDist = Math.min(dist, MAX_LINEAR_MPS * dtSec);
      nx += (dx / dist) * stepDist;
      ny += (dy / dist) * stepDist;
    }

    double curHeading = pose.getRotation().getRadians();
    double targetHeading = activeSetpoint.getRotation().getRadians();
    double dTheta = wrapRadians(targetHeading - curHeading);
    double maxTurn = MAX_ANGULAR_RAD_PER_SEC * dtSec;
    double appliedTurn = Math.max(-maxTurn, Math.min(maxTurn, dTheta));
    double newHeading = curHeading + appliedTurn;

    this.vxFieldMps = (nx - pose.getX()) / dtSec;
    this.vyFieldMps = (ny - pose.getY()) / dtSec;
    this.omegaRadPerSec = appliedTurn / dtSec;
    this.pose = new Pose2d(new Translation2d(nx, ny), Rotation2d.fromRadians(newHeading));
  }

  /**
   * Steps the simulated chassis using field-frame velocities (e.g. from PolarAutoAlignController).
   */
  public void stepVelocity(double vxMps, double vyMps, double omegaRadSec, double dtSec) {
    if (dtSec <= 0.0) {
      return;
    }
    double speed = Math.hypot(vxMps, vyMps);
    double scale = speed > MAX_LINEAR_MPS ? (MAX_LINEAR_MPS / speed) : 1.0;
    double clampedVx = vxMps * scale;
    double clampedVy = vyMps * scale;
    double clampedOmega =
        Math.max(-MAX_ANGULAR_RAD_PER_SEC, Math.min(MAX_ANGULAR_RAD_PER_SEC, omegaRadSec));

    this.vxFieldMps = clampedVx;
    this.vyFieldMps = clampedVy;
    this.omegaRadPerSec = clampedOmega;

    double nx = pose.getX() + clampedVx * dtSec;
    double ny = pose.getY() + clampedVy * dtSec;
    double newHeading = pose.getRotation().getRadians() + clampedOmega * dtSec;
    this.pose = new Pose2d(new Translation2d(nx, ny), Rotation2d.fromRadians(newHeading));
  }

  public boolean isAtPose(Pose2d target) {
    double dist = pose.getTranslation().getDistance(target.getTranslation());
    double headingErr =
        Math.abs(wrapRadians(target.getRotation().getRadians() - pose.getRotation().getRadians()));
    return dist <= POSITION_TOLERANCE_M && headingErr <= HEADING_TOLERANCE_RAD;
  }

  /** Commands v3 coroutine that drives smoothly to {@code targetPose} until within tolerance. */
  public Command driveToPose(Pose2d targetPose) {
    return Command.noRequirements(
            co -> {
              setTargetPose(targetPose);
              while (!isAtPose(targetPose)) {
                co.yield();
              }
            })
        .named("SimSwerve.driveToPose");
  }

  private static double wrapRadians(double rad) {
    double r = (rad + Math.PI) % (2.0 * Math.PI);
    if (r < 0.0) {
      r += 2.0 * Math.PI;
    }
    return r - Math.PI;
  }
}
