// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.subsystems;

import frc.robot.sim.YapsPhysicsSimulator;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.runtime.YapsWorldSnapshot;

/**
 * Kinematic swerve chassis model configured to 6328 Darwin's DriveConstants (4.2 m/s linear, 5.374
 * rad/s angular) for desktop simulation of YAPL + YAECE encounters.
 */
public final class SimSwerveSubsystem {
  public static final double DARWIN_MAX_LINEAR_MPS = 4.2;
  public static final double DARWIN_MAX_ANGULAR_RAD_PER_SEC = 5.374;
  private static final double POSITION_TOLERANCE_M = 0.18;
  private static final double HEADING_TOLERANCE_RAD = Math.toRadians(4.0);

  private Pose2d pose;
  private Pose2d activeSetpoint;
  private double vxFieldMps = 0.0;
  private double vyFieldMps = 0.0;
  private double omegaRadPerSec = 0.0;
  private YapsPhysicsSimulator yapsPhysics;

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

  /** Attaches live YAPS MuJoCo 4.1.0 physics as the authoritative closed-loop chassis plant. */
  public void attachYapsPhysics(YapsPhysicsSimulator yapsPhysics) {
    this.yapsPhysics = yapsPhysics;
  }

  public void setTargetPose(Pose2d target) {
    this.activeSetpoint = target;
  }

  /** Applies post-collision rigid-body position resolution with exact rotated-bumper wall clamp. */
  public void setPosition(Translation2d resolvedPosition) {
    setPosition(resolvedPosition, 0.0);
  }

  /** Applies post-collision position resolution clamping both bumper and extended intake inside walls. */
  public void setPosition(Translation2d resolvedPosition, double frontIntakeExtensionM) {
    double heading = pose.getRotation().getRadians();
    Translation2d clamped =
        clampInsideWallsForHeading(
            resolvedPosition.getX(), resolvedPosition.getY(), heading, frontIntakeExtensionM);
    this.pose = new Pose2d(clamped, pose.getRotation());
    if (yapsPhysics != null) {
      var yp = yapsPhysics.robotPoseBlueOrigin(0);
      if (Math.hypot(yp.xMeters() - clamped.getX(), yp.yMeters() - clamped.getY()) > 0.60) {
        yapsPhysics.setRobotPose(clamped.getX(), clamped.getY(), heading);
      }
    }
  }

  /** Clamps Darwin's 33"x34" bumper + optional front intake extension strictly inside [0,16.54]x[0,8.21]. */
  public static Translation2d clampInsideWallsForHeading(double x, double y, double headingRad) {
    return clampInsideWallsForHeading(x, y, headingRad, 0.0);
  }

  public static Translation2d clampInsideWallsForHeading(
      double x, double y, double headingRad, double frontIntakeExtensionM) {
    double cos = Math.cos(headingRad);
    double sin = Math.sin(headingRad);
    double frontX = 0.420 + Math.max(0.0, frontIntakeExtensionM);
    double rearX = -0.420;
    double halfY = 0.432;
    double[][] corners = {
      {frontX, halfY},
      {frontX, -halfY},
      {rearX, halfY},
      {rearX, -halfY}
    };
    double minDx = Double.POSITIVE_INFINITY;
    double maxDx = Double.NEGATIVE_INFINITY;
    double minDy = Double.POSITIVE_INFINITY;
    double maxDy = Double.NEGATIVE_INFINITY;
    for (double[] pt : corners) {
      double wx = pt[0] * cos - pt[1] * sin;
      double wy = pt[0] * sin + pt[1] * cos;
      minDx = Math.min(minDx, wx);
      maxDx = Math.max(maxDx, wx);
      minDy = Math.min(minDy, wy);
      maxDy = Math.max(maxDy, wy);
    }
    double pad = 0.015;
    double cx = Math.max(-minDx + pad, Math.min(16.54 - maxDx - pad, x));
    double cy = Math.max(-minDy + pad, Math.min(8.21 - maxDy - pad, y));
    return new Translation2d(cx, cy);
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
      double stepDist = Math.min(dist, DARWIN_MAX_LINEAR_MPS * dtSec);
      nx += (dx / dist) * stepDist;
      ny += (dy / dist) * stepDist;
    }

    double curHeading = pose.getRotation().getRadians();
    double targetHeading = activeSetpoint.getRotation().getRadians();
    double dTheta = wrapRadians(targetHeading - curHeading);
    double maxTurn = DARWIN_MAX_ANGULAR_RAD_PER_SEC * dtSec;
    double appliedTurn = Math.max(-maxTurn, Math.min(maxTurn, dTheta));
    double newHeading = curHeading + appliedTurn;

    this.vxFieldMps = (nx - pose.getX()) / dtSec;
    this.vyFieldMps = (ny - pose.getY()) / dtSec;
    this.omegaRadPerSec = appliedTurn / dtSec;
    this.pose = new Pose2d(new Translation2d(nx, ny), Rotation2d.fromRadians(newHeading));
  }

  /** Steps the simulated chassis using field-frame velocities (e.g. from YAPL + CBF filter). */
  public void stepVelocity(double vxMps, double vyMps, double omegaRadSec, double dtSec) {
    if (dtSec <= 0.0) {
      return;
    }
    double speed = Math.hypot(vxMps, vyMps);
    double scale = speed > DARWIN_MAX_LINEAR_MPS ? (DARWIN_MAX_LINEAR_MPS / speed) : 1.0;
    double clampedVx = vxMps * scale;
    double clampedVy = vyMps * scale;
    double clampedOmega =
        Math.max(
            -DARWIN_MAX_ANGULAR_RAD_PER_SEC, Math.min(DARWIN_MAX_ANGULAR_RAD_PER_SEC, omegaRadSec));

    if (yapsPhysics != null) {
      yapsPhysics.setHolonomicDriveTarget(clampedVx, clampedVy, clampedOmega);
      YapsWorldSnapshot snap = yapsPhysics.stepPeriod();
      var bp = snap.robotPoseBlueOrigin();
      double nx = bp.xMeters();
      double ny = bp.yMeters();
      double qw = bp.qw();
      double qx = bp.qx();
      double qy = bp.qy();
      double qz = bp.qz();
      double newHeading = Math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
      this.vxFieldMps = (nx - pose.getX()) / dtSec;
      this.vyFieldMps = (ny - pose.getY()) / dtSec;
      this.omegaRadPerSec = wrapRadians(newHeading - pose.getRotation().getRadians()) / dtSec;
      this.pose = new Pose2d(new Translation2d(nx, ny), Rotation2d.fromRadians(newHeading));
      return;
    }

    double maxDeltaV = 10.0 * dtSec;
    double dvx = clampedVx - this.vxFieldMps;
    double dvy = clampedVy - this.vyFieldMps;
    double dvMag = Math.hypot(dvx, dvy);
    if (dvMag > maxDeltaV && dvMag > 1e-6) {
      double s = maxDeltaV / dvMag;
      this.vxFieldMps += dvx * s;
      this.vyFieldMps += dvy * s;
    } else {
      this.vxFieldMps = clampedVx;
      this.vyFieldMps = clampedVy;
    }
    this.omegaRadPerSec = clampedOmega;

    double newHeading = pose.getRotation().getRadians() + clampedOmega * dtSec;
    Translation2d clamped =
        clampInsideWallsForHeading(
            pose.getX() + this.vxFieldMps * dtSec,
            pose.getY() + this.vyFieldMps * dtSec,
            newHeading);
    this.pose = new Pose2d(clamped, Rotation2d.fromRadians(newHeading));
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
