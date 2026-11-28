// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yaece.perception.GamePieceObservation6DoF;
import yaece.perception.RobotAffiliation;
import yaece.perception.RobotObservation;
import yaece.season.AllianceSide;
import yaece.season.FieldMirroring;
import yaece.season.SeasonConfig;
import yaece.season.StaticObstacleSpec;

/**
 * Simulates a full 6-robot FRC 2026 REBUILT field (2 allies + 3 opponents + 16 floor FUEL pieces)
 * generating sensor-agnostic {@link Pose3d} observations while keeping all simulated robots outside
 * solid {@link StaticObstacleSpec} field elements (Hubs, Towers, and Trench Pillars).
 */
public final class RebuiltFieldSimulator {
  private static final double FUEL_Z = 0.075;
  private static final double PICKUP_RADIUS_M = 0.65;
  private static final double ROBOT_OBSTACLE_CLEARANCE_M = 0.48;

  private final SeasonConfig season;
  private final List<Translation2d> floorFuel = new ArrayList<>();

  public RebuiltFieldSimulator() {
    this(SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json"));
  }

  public RebuiltFieldSimulator(SeasonConfig season) {
    this.season = season;
    resetFieldFuel();
  }

  public void resetFieldFuel() {
    floorFuel.clear();
    // Neutral Zone & Blue Alliance Zone FUEL cluster (canonical Blue origin, clear of obstacles)
    double[] xs = {2.8, 3.3, 6.2, 6.8, 7.4, 8.0, 8.6, 9.2};
    double[] ys = {2.1, 5.9, 1.8, 3.2, 4.9, 6.3, 2.7, 5.4};
    for (int i = 0; i < xs.length; i++) {
      floorFuel.add(new Translation2d(xs[i], ys[i]));
      floorFuel.add(new Translation2d(xs[i] + 0.35, Math.min(7.4, ys[i] + 0.45)));
    }
  }

  /** Consumes the closest floor FUEL piece if the ego robot is within pickup reach. */
  public boolean tryConsumeNearestFuel(Translation2d egoPos) {
    int bestIdx = -1;
    double bestDist = PICKUP_RADIUS_M;
    for (int i = 0; i < floorFuel.size(); i++) {
      double d = floorFuel.get(i).getDistance(egoPos);
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    if (bestIdx >= 0) {
      floorFuel.remove(bestIdx);
      if (floorFuel.size() < 6) {
        floorFuel.add(new Translation2d(7.2 + (bestIdx % 3) * 0.5, 2.2 + (bestIdx % 4) * 1.2));
      }
      return true;
    }
    return false;
  }

  public List<GamePieceObservation6DoF> observeGamePieces(double timestampSec) {
    List<GamePieceObservation6DoF> out = new ArrayList<>(floorFuel.size());
    for (Translation2d pt : floorFuel) {
      out.add(
          GamePieceObservation6DoF.field6DoF(
              0,
              new Pose3d(new Translation3d(pt.getX(), pt.getY(), FUEL_Z), new Rotation3d()),
              0.95,
              timestampSec));
    }
    return out;
  }

  /** Generates 2 moving allies and 3 moving opponents kept outside solid field obstacles. */
  public List<RobotObservation> observeOtherRobots(double elapsedSec, double timestampSec) {
    List<RobotObservation> robots = new ArrayList<>(5);

    // 2 Blue Allies cycling in the Neutral/Blue zones
    Translation2d a1 =
        pushOutsideObstacles(
            new Translation2d(
                6.3 + 1.4 * Math.sin(elapsedSec * 0.35), 5.6 + 0.7 * Math.cos(elapsedSec * 0.40)));
    robots.add(
        RobotObservation.fieldRobot(
            new Pose3d(a1.getX(), a1.getY(), 0.0, new Rotation3d()),
            RobotAffiliation.ALLY,
            0.94,
            timestampSec));

    Translation2d a2 =
        pushOutsideObstacles(
            new Translation2d(
                6.2 + 1.3 * Math.cos(elapsedSec * 0.30), 2.4 + 0.7 * Math.sin(elapsedSec * 0.45)));
    robots.add(
        RobotObservation.fieldRobot(
            new Pose3d(a2.getX(), a2.getY(), 0.0, new Rotation3d()),
            RobotAffiliation.ALLY,
            0.94,
            timestampSec));

    // Opponent 1: High-threat Red cycler (moves toward Red TOWER during Endgame to test G420)
    Translation2d o1;
    if (elapsedSec >= 130.0) {
      o1 = new Translation2d(15.20, 4.03); // Inside Red TOWER G420 zone, clear of solid tower base
    } else {
      o1 =
          pushOutsideObstacles(
              new Translation2d(
                  9.8 + 1.1 * Math.sin(elapsedSec * 0.42),
                  4.0 + 1.9 * Math.cos(elapsedSec * 0.38)));
    }
    robots.add(
        RobotObservation.fieldRobot(
            new Pose3d(o1.getX(), o1.getY(), 0.0, new Rotation3d()),
            RobotAffiliation.OPPONENT,
            0.96,
            timestampSec));

    // Opponent 2: Midfield sweeper
    Translation2d o2 =
        pushOutsideObstacles(
            new Translation2d(
                9.0 + 1.5 * Math.cos(elapsedSec * 0.50), 2.4 + 1.1 * Math.sin(elapsedSec * 0.32)));
    robots.add(
        RobotObservation.fieldRobot(
            new Pose3d(o2.getX(), o2.getY(), 0.0, new Rotation3d()),
            RobotAffiliation.OPPONENT,
            0.93,
            timestampSec));

    // Opponent 3: North lane defender
    Translation2d o3 =
        pushOutsideObstacles(
            new Translation2d(
                10.2 + 0.9 * Math.sin(elapsedSec * 0.28), 5.8 + 0.6 * Math.cos(elapsedSec * 0.36)));
    robots.add(
        RobotObservation.fieldRobot(
            new Pose3d(o3.getX(), o3.getY(), 0.0, new Rotation3d()),
            RobotAffiliation.OPPONENT,
            0.92,
            timestampSec));

    return robots;
  }

  /** Projects a point outside any inflated chassis-blocking {@link StaticObstacleSpec} polygon. */
  private Translation2d pushOutsideObstacles(Translation2d pt) {
    Translation2d current = pt;
    for (StaticObstacleSpec obs : season.staticObstacles()) {
      if (!obs.blocksChassis()) {
        continue;
      }
      List<Translation2d> poly = season.resolvedObstaclePolygon(obs, AllianceSide.BLUE);
      List<Translation2d> inflated = inflateRect(poly, ROBOT_OBSTACLE_CLEARANCE_M);
      if (FieldMirroring.polygonContainsPoint(inflated, current)) {
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;
        for (Translation2d v : inflated) {
          minX = Math.min(minX, v.getX());
          maxX = Math.max(maxX, v.getX());
          minY = Math.min(minY, v.getY());
          maxY = Math.max(maxY, v.getY());
        }
        double dLeft = Math.abs(current.getX() - minX);
        double dRight = Math.abs(maxX - current.getX());
        double dBottom = Math.abs(current.getY() - minY);
        double dTop = Math.abs(maxY - current.getY());
        double minD = Math.min(Math.min(dLeft, dRight), Math.min(dBottom, dTop));
        if (minD == dLeft) {
          current = new Translation2d(minX - 0.05, current.getY());
        } else if (minD == dRight) {
          current = new Translation2d(maxX + 0.05, current.getY());
        } else if (minD == dBottom) {
          current = new Translation2d(current.getX(), minY - 0.05);
        } else {
          current = new Translation2d(current.getX(), maxY + 0.05);
        }
      }
    }
    return current;
  }

  private static List<Translation2d> inflateRect(List<Translation2d> poly, double pad) {
    double minX = Double.POSITIVE_INFINITY;
    double maxX = Double.NEGATIVE_INFINITY;
    double minY = Double.POSITIVE_INFINITY;
    double maxY = Double.NEGATIVE_INFINITY;
    for (Translation2d v : poly) {
      minX = Math.min(minX, v.getX());
      maxX = Math.max(maxX, v.getX());
      minY = Math.min(minY, v.getY());
      maxY = Math.max(maxY, v.getY());
    }
    return List.of(
        new Translation2d(minX - pad, minY - pad),
        new Translation2d(maxX + pad, minY - pad),
        new Translation2d(maxX + pad, maxY + pad),
        new Translation2d(minX - pad, maxY + pad));
  }
}
