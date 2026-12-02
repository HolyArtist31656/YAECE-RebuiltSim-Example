// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yaece.perception.GamePieceObservation6DoF;
import yaece.perception.RobotAffiliation;
import yaece.perception.RobotObservation;
import yaece.season.AllianceSide;
import yaece.season.SeasonConfig;
import yaece.season.StaticObstacleSpec;

/**
 * Full-field 6-robot FRC 2026 REBUILT simulator with real 3D rigid-body FUEL physics:
 *
 * <ul>
 *   <li>Every FUEL ball has live 3D position, velocity, spin/roll orientation, gravity, carpet
 *       bounce restitution, rolling friction, wall/Hub/Trench bounces, elastic ball-to-ball
 *       scattering, and robot-bumper bumping.
 *   <li>Shuttled FUEL flies in real 3D parabolic arcs from the launching robot into the Alliance
 *       Zone, bounces on the carpet, and rolls into staged piles; Hub-scored FUEL ejects off the
 *       Hub's Neutral-Zone exit ramp after a 2.0 s chute transit delay.
 *   <li>Hard 2D static-obstacle push-out and 6-robot rigid-body pairwise separation ensure zero
 *       Hub clipping and zero robot overlap.
 * </ul>
 */
public final class RebuiltFieldSimulator {
  public static final double ROBOT_RADIUS_M = 0.44;
  public static final double MIN_ROBOT_SPACING_M = 0.90;
  public static final double FUEL_RADIUS_M = 0.075;

  private static final double FIELD_LENGTH_M = 16.54;
  private static final double FIELD_WIDTH_M = 8.21;
  private static final double GRAVITY_MPS2 = 9.81;
  private static final double FLOOR_RESTITUTION = 0.56;
  private static final double WALL_RESTITUTION = 0.60;
  private static final double BALL_RESTITUTION = 0.55;
  private static final double ROLLING_FRICTION_MPS2 = 0.95;
  private static final double AIR_DRAG_PER_SEC = 0.16;
  private static final double PICKUP_RADIUS_M = 0.85;
  private static final double MAX_INTAKE_Z_M = 0.28;
  private static final double HUB_CHUTE_TRANSIT_SEC = 2.0;
  private static final double OUTPOST_DROP_INTERVAL_SEC = 1.6;
  private static final int INITIAL_OUTPOST_RESERVE_PER_SIDE = 24;

  private static final Translation2d BLUE_HUB = new Translation2d(4.62, 4.03);
  private static final Translation2d RED_HUB = new Translation2d(11.92, 4.03);
  private static final Translation2d BLUE_OUTPOST = new Translation2d(1.05, 1.45);
  private static final Translation2d RED_OUTPOST = new Translation2d(15.49, 6.76);

  private record ObstacleRect(double minX, double minY, double maxX, double maxY) {
    boolean contains(Translation2d pt, double pad) {
      return pt.getX() >= minX - pad
          && pt.getX() <= maxX + pad
          && pt.getY() >= minY - pad
          && pt.getY() <= maxY + pad;
    }
  }

  private record HubReturnEntry(boolean blueHub, double releaseTimeSec) {}

  private static final class FuelBody {
    double x;
    double y;
    double z;
    double vx;
    double vy;
    double vz;
    double roll;
    double pitch;

    FuelBody(double x, double y, double z, double vx, double vy, double vz) {
      this.x = x;
      this.y = y;
      this.z = z;
      this.vx = vx;
      this.vy = vy;
      this.vz = vz;
    }

    Translation2d xy() {
      return new Translation2d(x, y);
    }
  }

  private static final class SimAgent {
    final RobotAffiliation affiliation;
    final double maxSpeedMps;
    final int capacity;
    final boolean defender;
    final boolean shuttleSpecialist;
    Translation2d pos;
    double vx = 0.0;
    double vy = 0.0;
    int heldFuel;
    double actionCooldownSec = 0.0;
    double laneBiasY;

    SimAgent(
        RobotAffiliation affiliation,
        Translation2d startPos,
        double maxSpeedMps,
        int capacity,
        int preload,
        boolean defender,
        boolean shuttleSpecialist,
        double laneBiasY) {
      this.affiliation = affiliation;
      this.pos = startPos;
      this.maxSpeedMps = maxSpeedMps;
      this.capacity = capacity;
      this.heldFuel = preload;
      this.defender = defender;
      this.shuttleSpecialist = shuttleSpecialist;
      this.laneBiasY = laneBiasY;
    }
  }

  private final List<ObstacleRect> staticObstacles = new ArrayList<>();
  private final List<FuelBody> floorFuel = new ArrayList<>();
  private final List<SimAgent> agents = new ArrayList<>();
  private final Deque<HubReturnEntry> hubReturnQueue = new ArrayDeque<>();

  private int blueOutpostReserve = INITIAL_OUTPOST_RESERVE_PER_SIDE;
  private int redOutpostReserve = INITIAL_OUTPOST_RESERVE_PER_SIDE;
  private double lastBlueOutpostDropSec = -10.0;
  private double lastRedOutpostDropSec = -10.0;

  private int allyScoredPoints = 0;
  private int opponentScoredPoints = 0;
  private int totalFuelShuttled = 0;
  private int totalHubReturnsReleased = 0;
  private int fuelBounceCount = 0;
  private int fuelBallCollisionCount = 0;
  private int fuelRobotBumpCount = 0;
  private int scatterCounter = 0;
  private double minObservedRobotSpacingMeters = Double.POSITIVE_INFINITY;
  private int staticObstaclePenetrationCount = 0;

  public RebuiltFieldSimulator(SeasonConfig season) {
    for (StaticObstacleSpec obs : season.staticObstacles()) {
      if (!obs.blocksChassis()) {
        continue;
      }
      List<Translation2d> poly = season.resolvedObstaclePolygon(obs, AllianceSide.BLUE);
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
      staticObstacles.add(new ObstacleRect(minX, minY, maxX, maxY));
    }
    // Match NavGrid behind-Tower seals so goalPos and fallbacks never route through/behind Towers
    staticObstacles.add(new ObstacleRect(0.0, 3.05, 1.15, 5.05));
    staticObstacles.add(new ObstacleRect(15.39, 3.05, 16.54, 5.05));

    // 2 fast game-playing Blue Allies (1 scorer/cycler + 1 Neutral-Zone shuttler/cycler)
    agents.add(
        new SimAgent(
            RobotAffiliation.ALLY, new Translation2d(2.35, 6.20), 4.3, 18, 6, false, false, 6.6));
    agents.add(
        new SimAgent(
            RobotAffiliation.ALLY, new Translation2d(2.35, 1.85), 4.4, 18, 6, false, true, 1.5));

    // 3 fast game-playing Red Opponents (254 scorer, 1678 cycler/shuttler, 9999 corridor defender)
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT,
            new Translation2d(14.15, 6.20),
            4.8,
            22,
            6,
            false,
            false,
            6.5));
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT,
            new Translation2d(14.15, 1.90),
            4.5,
            20,
            6,
            false,
            true,
            1.6));
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT,
            new Translation2d(11.10, 4.03),
            4.3,
            12,
            6,
            true,
            false,
            4.0));

    resetFieldFuel();
  }

  /**
   * Initializes the authentic conserved REBUILT FUEL pool: Neutral Zone center pool only (plus
   * robot preloads and finite Outpost reserves; zero random Alliance Zone floor scatter).
   */
  public void resetFieldFuel() {
    floorFuel.clear();
    hubReturnQueue.clear();
    blueOutpostReserve = INITIAL_OUTPOST_RESERVE_PER_SIDE;
    redOutpostReserve = INITIAL_OUTPOST_RESERVE_PER_SIDE;
    lastBlueOutpostDropSec = -10.0;
    lastRedOutpostDropSec = -10.0;

    // 120 FUEL organized cleanly in the Neutral Zone center pool
    int cols = 10;
    int rows = 12;
    for (int c = 0; c < cols; c++) {
      double x = 6.40 + c * ((10.14 - 6.40) / (cols - 1));
      for (int r = 0; r < rows; r++) {
        double y = 1.15 + r * ((7.05 - 1.15) / (rows - 1));
        addFuelIfClear(new Translation2d(x, y));
      }
    }
  }

  /** Enqueues a scored FUEL for 2.0 s Hub chute transit and Neutral-Zone ramp re-introduction. */
  public void enqueueHubReturn(boolean blueHub, double nowSec) {
    hubReturnQueue.addLast(new HubReturnEntry(blueHub, nowSec + HUB_CHUTE_TRANSIT_SEC));
  }

  /**
   * Launches {@code count} shuttled FUEL in real 3D parabolic arcs from {@code launchPos} into the
   * target Alliance Zone so they fly, bounce on the carpet, roll, and scatter on impact.
   */
  public void shuttleFuelToAllianceZone(
      Translation2d launchPos, boolean toBlueAlliance, int count) {
    for (int i = 0; i < count; i++) {
      scatterCounter++;
      double fracX = ((scatterCounter * 37) % 19) / 18.0;
      double fracY = ((scatterCounter * 53) % 23) / 22.0;
      double targetX = toBlueAlliance ? (1.85 + fracX * 1.65) : (13.04 + fracX * 1.65);
      double targetY = 1.65 + fracY * 4.90;
      Translation2d landing = resolveStaticCollisions(new Translation2d(targetX, targetY), 0.30);

      double z0 = 0.56;
      double dist =
          Math.hypot(landing.getX() - launchPos.getX(), landing.getY() - launchPos.getY());
      double tof = Math.max(0.55, Math.min(1.15, dist / 5.4));
      double vx = (landing.getX() - launchPos.getX()) / tof;
      double vy = (landing.getY() - launchPos.getY()) / tof;
      double vz = (FUEL_RADIUS_M - z0 + 0.5 * GRAVITY_MPS2 * tof * tof) / tof;
      floorFuel.add(new FuelBody(launchPos.getX(), launchPos.getY(), z0, vx, vy, vz));
      totalFuelShuttled++;
    }
  }

  public int getFloorFuelCount() {
    return floorFuel.size();
  }

  public int getAllyScoredPoints() {
    return allyScoredPoints;
  }

  public int getOpponentScoredPoints() {
    return opponentScoredPoints;
  }

  public int getTotalFuelShuttled() {
    return totalFuelShuttled;
  }

  public int getTotalHubReturnsReleased() {
    return totalHubReturnsReleased;
  }

  public int getFuelBounceCount() {
    return fuelBounceCount;
  }

  public int getFuelBallCollisionCount() {
    return fuelBallCollisionCount;
  }

  public int getFuelRobotBumpCount() {
    return fuelRobotBumpCount;
  }

  public int getTotalConservedFuel(int egoHeldFuel) {
    int agentHeld = 0;
    for (SimAgent a : agents) {
      agentHeld += a.heldFuel;
    }
    return floorFuel.size()
        + egoHeldFuel
        + agentHeld
        + blueOutpostReserve
        + redOutpostReserve
        + hubReturnQueue.size();
  }

  public double getMinObservedRobotSpacingMeters() {
    return minObservedRobotSpacingMeters;
  }

  public int getStaticObstaclePenetrationCount() {
    return staticObstaclePenetrationCount;
  }

  public List<Translation2d> getOpponentPositions() {
    List<Translation2d> out = new ArrayList<>();
    for (SimAgent a : agents) {
      if (a.affiliation == RobotAffiliation.OPPONENT) {
        out.add(a.pos);
      }
    }
    return out;
  }

  public List<Translation2d> getAllOtherRobotPositions() {
    List<Translation2d> out = new ArrayList<>(agents.size());
    for (SimAgent a : agents) {
      out.add(a.pos);
    }
    return out;
  }

  public Translation2d findNearestFuel(Translation2d pos) {
    return findNearestFuelInXRange(pos, 0.0, FIELD_LENGTH_M);
  }

  public Translation2d findNearestFuelInXRange(Translation2d pos, double minX, double maxX) {
    Translation2d best = null;
    double bestDist = Double.POSITIVE_INFINITY;
    for (FuelBody b : floorFuel) {
      if (b.z > MAX_INTAKE_Z_M || b.x < minX || b.x > maxX || isUnreachablePocket(b.x, b.y)) {
        continue;
      }
      double d = Math.hypot(b.x - pos.getX(), b.y - pos.getY());
      if (d < bestDist) {
        bestDist = d;
        best = b.xy();
      }
    }
    return best;
  }

  /**
   * Directional wide-roller intake on the front of Darwin ({@code x_local in [+0.30, +0.74] m,
   * |y_local| <= 0.42 m}): collects up to {@code maxCount} floor balls simultaneously the instant
   * the extended roller edge touches them, while side/rear bumper contact bumps balls away.
   */
  public int consumeFuelInFrontRoller(Pose2d robotPose, int maxCount) {
    if (maxCount <= 0 || floorFuel.isEmpty()) {
      return 0;
    }
    double rx = robotPose.getX();
    double ry = robotPose.getY();
    double heading = robotPose.getRotation().getRadians();
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);

    int consumed = 0;
    for (int i = floorFuel.size() - 1; i >= 0 && consumed < maxCount; i--) {
      FuelBody b = floorFuel.get(i);
      if (b.z > MAX_INTAKE_Z_M) {
        continue;
      }
      double dx = b.x - rx;
      double dy = b.y - ry;
      double lx = dx * cos + dy * sin;
      double ly = -dx * sin + dy * cos;
      if (lx >= 0.18 && lx <= 0.82 && Math.abs(ly) <= 0.45) {
        floorFuel.remove(i);
        consumed++;
      }
    }
    return consumed;
  }

  public boolean tryConsumeNearestFuel(Translation2d egoPos) {
    int bestIdx = -1;
    double bestDist = PICKUP_RADIUS_M;
    for (int i = 0; i < floorFuel.size(); i++) {
      FuelBody b = floorFuel.get(i);
      if (b.z > MAX_INTAKE_Z_M) {
        continue;
      }
      double d = Math.hypot(b.x - egoPos.getX(), b.y - egoPos.getY());
      if (d <= bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    if (bestIdx >= 0) {
      floorFuel.remove(bestIdx);
      return true;
    }
    return false;
  }

  /** Pushes a circular robot cleanly out of all static obstacles and perimeter walls. */
  public Translation2d resolveStaticCollisions(Translation2d pos, double robotRadius) {
    double x = Math.max(robotRadius, Math.min(FIELD_LENGTH_M - robotRadius, pos.getX()));
    double y = Math.max(robotRadius, Math.min(FIELD_WIDTH_M - robotRadius, pos.getY()));

    for (int pass = 0; pass < 3; pass++) {
      for (ObstacleRect r : staticObstacles) {
        double cx = Math.max(r.minX(), Math.min(r.maxX(), x));
        double cy = Math.max(r.minY(), Math.min(r.maxY(), y));
        double dx = x - cx;
        double dy = y - cy;
        double distSq = dx * dx + dy * dy;

        if (distSq < 1e-10) {
          double dLeft = Math.abs(x - r.minX());
          double dRight = Math.abs(r.maxX() - x);
          double dBottom = Math.abs(y - r.minY());
          double dTop = Math.abs(r.maxY() - y);
          double minPen = Math.min(Math.min(dLeft, dRight), Math.min(dBottom, dTop));
          if (minPen == dLeft) {
            x = r.minX() - robotRadius - 0.01;
          } else if (minPen == dRight) {
            x = r.maxX() + robotRadius + 0.01;
          } else if (minPen == dBottom) {
            y = r.minY() - robotRadius - 0.01;
          } else {
            y = r.maxY() + robotRadius + 0.01;
          }
        } else if (distSq < robotRadius * robotRadius) {
          double dist = Math.sqrt(distSq);
          double push = (robotRadius - dist) + 0.005;
          x += (dx / dist) * push;
          y += (dy / dist) * push;
        }
      }
      x = Math.max(robotRadius, Math.min(FIELD_LENGTH_M - robotRadius, x));
      y = Math.max(robotRadius, Math.min(FIELD_WIDTH_M - robotRadius, y));
    }
    return new Translation2d(x, y);
  }

  /** Returns true if segment {@code a -> b} clips any static obstacle inflated by {@code pad}. */
  public boolean segmentIntersectsStaticObstacle(Translation2d a, Translation2d b, double pad) {
    double dist = a.getDistance(b);
    int samples = Math.max(2, (int) Math.ceil(dist / 0.20));
    for (int i = 0; i <= samples; i++) {
      double t = (double) i / samples;
      Translation2d p =
          new Translation2d(
              a.getX() + (b.getX() - a.getX()) * t, a.getY() + (b.getY() - a.getY()) * t);
      if (isInsideAnyStaticObstacle(p, pad)) {
        return true;
      }
    }
    return false;
  }

  public boolean isInsideAnyStaticObstacle(Translation2d pt, double pad) {
    for (ObstacleRect r : staticObstacles) {
      if (r.contains(pt, pad)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Resolves 6-robot rigid-body collisions, static-obstacle push-out, and steps full 3D FUEL
   * rigid-body physics (gravity, carpet bounce, rolling friction, wall/Hub bounce, ball-to-ball
   * scattering, and robot-bumper bumping).
   */
  public Translation2d resolveAllRobotCollisions(
      Translation2d egoPos,
      double egoHeadingRad,
      boolean egoIntakeDeployed,
      double egoVx,
      double egoVy,
      double dtSec) {
    int n = 1 + agents.size();
    double[] xs = new double[n];
    double[] ys = new double[n];
    double[] vxs = new double[n];
    double[] vys = new double[n];
    xs[0] = egoPos.getX();
    ys[0] = egoPos.getY();
    vxs[0] = egoVx;
    vys[0] = egoVy;
    for (int i = 0; i < agents.size(); i++) {
      xs[i + 1] = agents.get(i).pos.getX();
      ys[i + 1] = agents.get(i).pos.getY();
      vxs[i + 1] = agents.get(i).vx;
      vys[i + 1] = agents.get(i).vy;
    }

    for (int iter = 0; iter < 5; iter++) {
      for (int i = 0; i < n; i++) {
        for (int j = i + 1; j < n; j++) {
          double dx = xs[j] - xs[i];
          double dy = ys[j] - ys[i];
          double dist = Math.hypot(dx, dy);
          if (dist < MIN_ROBOT_SPACING_M) {
            double nx = dist > 1e-6 ? dx / dist : 1.0;
            double ny = dist > 1e-6 ? dy / dist : 0.0;
            double overlap = (MIN_ROBOT_SPACING_M - dist) + 0.004;
            double halfPush = 0.5 * overlap;
            double tx = -ny * 0.012;
            double ty = nx * 0.012;
            xs[i] -= nx * halfPush - tx;
            ys[i] -= ny * halfPush - ty;
            xs[j] += nx * halfPush + tx;
            ys[j] += ny * halfPush + ty;
          }
        }
      }
      for (int i = 0; i < n; i++) {
        Translation2d safe =
            resolveStaticCollisions(new Translation2d(xs[i], ys[i]), ROBOT_RADIUS_M);
        xs[i] = safe.getX();
        ys[i] = safe.getY();
      }
    }

    Translation2d resolvedEgo = new Translation2d(xs[0], ys[0]);
    for (int i = 0; i < agents.size(); i++) {
      agents.get(i).pos = new Translation2d(xs[i + 1], ys[i + 1]);
    }

    // Track live invariant telemetry across all 6 robots
    for (int i = 0; i < n; i++) {
      Translation2d pi = new Translation2d(xs[i], ys[i]);
      if (isInsideAnyStaticObstacle(pi, 0.10)) {
        staticObstaclePenetrationCount++;
      }
      for (int j = i + 1; j < n; j++) {
        double d = Math.hypot(xs[j] - xs[i], ys[j] - ys[i]);
        if (d < minObservedRobotSpacingMeters) {
          minObservedRobotSpacingMeters = d;
        }
      }
    }

    // Step 3D rigid-body FUEL physics with 2 substeps for crisp bouncing and ball-ball scattering
    stepFuelPhysics(dtSec, xs, ys, vxs, vys, egoHeadingRad, egoIntakeDeployed);
    return resolvedEgo;
  }

  private void stepFuelPhysics(
      double dtSec,
      double[] robotXs,
      double[] robotYs,
      double[] robotVxs,
      double[] robotVys,
      double egoHeadingRad,
      boolean egoIntakeDeployed) {
    if (dtSec <= 0.0 || floorFuel.isEmpty()) {
      return;
    }
    int substeps = 2;
    double subDt = dtSec / substeps;
    int ballCount = floorFuel.size();
    double minBallDist = 2.0 * FUEL_RADIUS_M;
    double minBallDistSq = minBallDist * minBallDist;
    double robotBumpRadius = ROBOT_RADIUS_M + FUEL_RADIUS_M;
    double robotBumpRadiusSq = robotBumpRadius * robotBumpRadius;

    for (int step = 0; step < substeps; step++) {
      // 1. Gravity, air drag, carpet rolling friction, floor/wall/Hub bounce
      for (int i = 0; i < ballCount; i++) {
        FuelBody b = floorFuel.get(i);
        boolean airborne = b.z > FUEL_RADIUS_M + 1e-3 || b.vz > 1e-3;
        if (airborne) {
          b.vz -= GRAVITY_MPS2 * subDt;
          double dragFactor = Math.max(0.0, 1.0 - AIR_DRAG_PER_SEC * subDt);
          b.vx *= dragFactor;
          b.vy *= dragFactor;
          b.vz *= dragFactor;
        } else {
          double speedXy = Math.hypot(b.vx, b.vy);
          if (speedXy > 1e-4) {
            double decel = Math.min(speedXy, ROLLING_FRICTION_MPS2 * subDt);
            double scale = (speedXy - decel) / speedXy;
            b.vx *= scale;
            b.vy *= scale;
          } else {
            b.vx = 0.0;
            b.vy = 0.0;
          }
        }

        b.x += b.vx * subDt;
        b.y += b.vy * subDt;
        b.z += b.vz * subDt;

        // Visual rolling orientation
        if (!airborne) {
          b.pitch += (b.vx * subDt) / FUEL_RADIUS_M;
          b.roll -= (b.vy * subDt) / FUEL_RADIUS_M;
        }

        // Floor carpet bounce
        if (b.z < FUEL_RADIUS_M) {
          b.z = FUEL_RADIUS_M;
          if (b.vz < -0.35) {
            b.vz = -b.vz * FLOOR_RESTITUTION;
            b.vx *= 0.90;
            b.vy *= 0.90;
            fuelBounceCount++;
          } else {
            b.vz = 0.0;
          }
        }

        // Perimeter wall bounces
        if (b.x < FUEL_RADIUS_M) {
          b.x = FUEL_RADIUS_M;
          b.vx = Math.abs(b.vx) * WALL_RESTITUTION;
          fuelBounceCount++;
        } else if (b.x > FIELD_LENGTH_M - FUEL_RADIUS_M) {
          b.x = FIELD_LENGTH_M - FUEL_RADIUS_M;
          b.vx = -Math.abs(b.vx) * WALL_RESTITUTION;
          fuelBounceCount++;
        }
        if (b.y < FUEL_RADIUS_M) {
          b.y = FUEL_RADIUS_M;
          b.vy = Math.abs(b.vy) * WALL_RESTITUTION;
          fuelBounceCount++;
        } else if (b.y > FIELD_WIDTH_M - FUEL_RADIUS_M) {
          b.y = FIELD_WIDTH_M - FUEL_RADIUS_M;
          b.vy = -Math.abs(b.vy) * WALL_RESTITUTION;
          fuelBounceCount++;
        }

        // Static obstacle bounces (Hubs, Towers, Trench pillars when below 1.85 m)
        if (b.z < 1.85) {
          for (ObstacleRect r : staticObstacles) {
            double cx = Math.max(r.minX(), Math.min(r.maxX(), b.x));
            double cy = Math.max(r.minY(), Math.min(r.maxY(), b.y));
            double dx = b.x - cx;
            double dy = b.y - cy;
            double distSq = dx * dx + dy * dy;
            if (distSq < FUEL_RADIUS_M * FUEL_RADIUS_M) {
              double nx;
              double ny;
              if (distSq < 1e-10) {
                nx = b.x < 0.5 * (r.minX() + r.maxX()) ? -1.0 : 1.0;
                ny = 0.0;
                b.x = nx < 0 ? r.minX() - FUEL_RADIUS_M - 0.005 : r.maxX() + FUEL_RADIUS_M + 0.005;
              } else {
                double dist = Math.sqrt(distSq);
                nx = dx / dist;
                ny = dy / dist;
                double push = (FUEL_RADIUS_M - dist) + 0.002;
                b.x += nx * push;
                b.y += ny * push;
              }
              double vn = b.vx * nx + b.vy * ny;
              if (vn < 0.0) {
                b.vx -= (1.0 + WALL_RESTITUTION) * vn * nx;
                b.vy -= (1.0 + WALL_RESTITUTION) * vn * ny;
                fuelBounceCount++;
              }
            }
          }
        }
      }

      // 2. Elastic 3D ball-to-ball collisions (scattering & pile bumping)
      for (int i = 0; i < ballCount; i++) {
        FuelBody a = floorFuel.get(i);
        for (int j = i + 1; j < ballCount; j++) {
          FuelBody b = floorFuel.get(j);
          double dx = b.x - a.x;
          double dy = b.y - a.y;
          double dz = b.z - a.z;
          double distSq = dx * dx + dy * dy + dz * dz;
          if (distSq < minBallDistSq) {
            double dist = Math.sqrt(distSq);
            double nx = dist > 1e-5 ? dx / dist : 1.0;
            double ny = dist > 1e-5 ? dy / dist : 0.0;
            double nz = dist > 1e-5 ? dz / dist : 0.0;
            double overlap = 0.5 * (minBallDist - dist);
            a.x -= nx * overlap;
            a.y -= ny * overlap;
            b.x += nx * overlap;
            b.y += ny * overlap;

            double rvx = b.vx - a.vx;
            double rvy = b.vy - a.vy;
            double rvz = b.vz - a.vz;
            double vn = rvx * nx + rvy * ny + rvz * nz;
            if (vn < 0.0) {
              double impulse = -0.5 * (1.0 + BALL_RESTITUTION) * vn;
              a.vx -= impulse * nx;
              a.vy -= impulse * ny;
              a.vz -= impulse * nz;
              b.vx += impulse * nx;
              b.vy += impulse * ny;
              b.vz += impulse * nz;
              fuelBallCollisionCount++;
            }
          }
        }
      }

      // 3. Robot-bumper-to-ball bumping (all 6 robots physically push & kick floor balls)
      for (int i = 0; i < ballCount; i++) {
        FuelBody b = floorFuel.get(i);
        if (b.z > 0.45) {
          continue;
        }
        for (int r = 0; r < robotXs.length; r++) {
          double dx = b.x - robotXs[r];
          double dy = b.y - robotYs[r];
          double distSq = dx * dx + dy * dy;
          if (distSq < robotBumpRadiusSq) {
            // Do not bumper-kick balls sitting in front of Darwin's deployed intake roller
            if (r == 0 && egoIntakeDeployed) {
              double lx = dx * Math.cos(egoHeadingRad) + dy * Math.sin(egoHeadingRad);
              if (lx > 0.12) {
                continue;
              }
            }
            double dist = Math.sqrt(distSq);
            double nx = dist > 1e-5 ? dx / dist : 1.0;
            double ny = dist > 1e-5 ? dy / dist : 0.0;
            double push = (robotBumpRadius - dist) + 0.005;
            b.x += nx * push;
            b.y += ny * push;
            double relVn = (b.vx - robotVxs[r]) * nx + (b.vy - robotVys[r]) * ny;
            if (relVn < 0.5) {
              double kick = (0.65 - relVn) * 0.85;
              b.vx += nx * kick;
              b.vy += ny * kick;
              fuelRobotBumpCount++;
            }
          }
        }
      }
    }
  }

  /**
   * Advances all 5 allies & opponents, releases Hub chute returns, handles finite Human Player
   * Outpost drops, and executes Neutral-to-Alliance shuttling during inactive shifts.
   */
  public void stepAgents(
      double dtSec,
      double simTimeSec,
      Translation2d egoPos,
      boolean blueHubActive,
      boolean redHubActive) {
    releaseReadyHubReturns(simTimeSec);
    stepHumanPlayerOutposts(simTimeSec);

    for (SimAgent agent : agents) {
      agent.actionCooldownSec = Math.max(0.0, agent.actionCooldownSec - dtSec);
      boolean isBlue = agent.affiliation == RobotAffiliation.ALLY;
      boolean myHubActive = isBlue ? blueHubActive : redHubActive;
      Translation2d myHub = isBlue ? BLUE_HUB : RED_HUB;
      Translation2d goal;

      if (agent.defender) {
        double clampX = Math.max(5.8, Math.min(10.8, egoPos.getX() + 1.1));
        double clampY = Math.max(1.1, Math.min(7.1, egoPos.getY()));
        goal = resolveStaticCollisions(new Translation2d(clampX, clampY), ROBOT_RADIUS_M + 0.08);
      } else if (myHubActive && agent.heldFuel >= Math.max(4, agent.capacity / 2)) {
        double shootX = isBlue ? 2.85 : 13.69;
        double shootY = agent.pos.getY() >= 4.03 ? 5.30 : 2.75;
        goal = new Translation2d(shootX, shootY);
      } else if (!myHubActive && agent.heldFuel >= 6) {
        double shuttleX = isBlue ? 6.20 : 10.34;
        goal = new Translation2d(shuttleX, agent.laneBiasY);
      } else {
        Translation2d targetFuel = null;
        if (myHubActive) {
          targetFuel =
              isBlue
                  ? findNearestFuelInXRange(agent.pos, 0.6, 4.1)
                  : findNearestFuelInXRange(agent.pos, 12.4, 15.9);
        }
        if (targetFuel == null) {
          targetFuel = findNearestFuelInXRange(agent.pos, 5.2, 11.3);
        }
        if (targetFuel == null) {
          targetFuel = findNearestFuel(agent.pos);
        }
        goal = targetFuel != null ? targetFuel : new Translation2d(8.27, agent.laneBiasY);
      }

      Translation2d steerTarget = goal;
      if (segmentIntersectsStaticObstacle(agent.pos, goal, ROBOT_RADIUS_M + 0.05)) {
        double bypassY = agent.pos.getY() >= 4.03 ? 7.55 : 0.65;
        double midX = 0.5 * (agent.pos.getX() + goal.getX());
        steerTarget =
            resolveStaticCollisions(new Translation2d(midX, bypassY), ROBOT_RADIUS_M + 0.08);
      }

      double dx = steerTarget.getX() - agent.pos.getX();
      double dy = steerTarget.getY() - agent.pos.getY();
      double dist = Math.hypot(dx, dy);
      if (dist > 0.15) {
        double speed = Math.min(agent.maxSpeedMps, dist * 3.0);
        agent.vx = (dx / dist) * speed;
        agent.vy = (dy / dist) * speed;
        Translation2d next =
            new Translation2d(
                agent.pos.getX() + agent.vx * dtSec, agent.pos.getY() + agent.vy * dtSec);
        agent.pos = resolveStaticCollisions(next, ROBOT_RADIUS_M);
      } else {
        agent.vx = 0.0;
        agent.vy = 0.0;
      }

      if (agent.heldFuel < agent.capacity && tryConsumeNearestFuel(agent.pos)) {
        agent.heldFuel++;
      }

      boolean onAllianceSide = isBlue ? agent.pos.getX() <= 4.15 : agent.pos.getX() >= 12.39;
      if (myHubActive
          && onAllianceSide
          && agent.heldFuel > 0
          && agent.actionCooldownSec <= 0.0
          && agent.pos.getDistance(myHub) <= 3.9) {
        agent.heldFuel--;
        agent.actionCooldownSec = 0.24;
        if (isBlue) {
          allyScoredPoints++;
        } else {
          opponentScoredPoints++;
        }
        enqueueHubReturn(isBlue, simTimeSec);
      } else if (!myHubActive
          && !agent.defender
          && agent.heldFuel > 0
          && agent.actionCooldownSec <= 0.0
          && agent.pos.getX() >= 5.2
          && agent.pos.getX() <= 11.3) {
        agent.heldFuel--;
        agent.actionCooldownSec = 0.30;
        shuttleFuelToAllianceZone(agent.pos, isBlue, 1);
      }
    }
  }

  private void releaseReadyHubReturns(double simTimeSec) {
    while (!hubReturnQueue.isEmpty() && hubReturnQueue.peekFirst().releaseTimeSec() <= simTimeSec) {
      HubReturnEntry entry = hubReturnQueue.removeFirst();
      scatterCounter++;
      double fracY = ((scatterCounter * 41) % 17) / 16.0;
      double speedFrac = ((scatterCounter * 29) % 13) / 12.0;
      double exitX = entry.blueHub() ? 5.38 : 11.16;
      double exitY = 3.15 + fracY * 1.75;
      double vx = (entry.blueHub() ? 1.0 : -1.0) * (1.85 + speedFrac * 1.25);
      double vy = (fracY - 0.5) * 1.6;
      double vz = -0.35;
      floorFuel.add(new FuelBody(exitX, exitY, 0.85, vx, vy, vz));
      totalHubReturnsReleased++;
    }
  }

  private void stepHumanPlayerOutposts(double simTimeSec) {
    if (blueOutpostReserve > 0
        && (simTimeSec - lastBlueOutpostDropSec) >= OUTPOST_DROP_INTERVAL_SEC
        && countFuelNear(BLUE_OUTPOST, 1.5) < 4) {
      blueOutpostReserve--;
      lastBlueOutpostDropSec = simTimeSec;
      scatterCounter++;
      double vy = ((scatterCounter % 5) - 2) * 0.22;
      floorFuel.add(new FuelBody(0.65, 1.45, 0.88, 1.65, vy, -0.25));
    }
    if (redOutpostReserve > 0
        && (simTimeSec - lastRedOutpostDropSec) >= OUTPOST_DROP_INTERVAL_SEC
        && countFuelNear(RED_OUTPOST, 1.5) < 4) {
      redOutpostReserve--;
      lastRedOutpostDropSec = simTimeSec;
      scatterCounter++;
      double vy = ((scatterCounter % 5) - 2) * 0.22;
      floorFuel.add(new FuelBody(15.89, 6.76, 0.88, -1.65, vy, -0.25));
    }
  }

  private int countFuelNear(Translation2d center, double radius) {
    int count = 0;
    for (FuelBody b : floorFuel) {
      if (Math.hypot(b.x - center.getX(), b.y - center.getY()) <= radius) {
        count++;
      }
    }
    return count;
  }

  public boolean hasFuelNear(Translation2d target, double radiusMeters) {
    if (target == null) {
      return false;
    }
    for (FuelBody b : floorFuel) {
      if (b.z <= MAX_INTAKE_Z_M
          && Math.hypot(b.x - target.getX(), b.y - target.getY()) <= radiusMeters) {
        return true;
      }
    }
    return false;
  }

  /**
   * Selects the best floor FUEL in {@code [minX, maxX]} with a forward-heading continuity bonus so
   * robots sweep smoothly through clusters instead of zig-zagging 180 degrees.
   */
  public Translation2d findBestSweepFuel(
      Translation2d pos, double vx, double vy, double minX, double maxX) {
    double speed = Math.hypot(vx, vy);
    double dirX = speed > 0.25 ? vx / speed : 0.0;
    double dirY = speed > 0.25 ? vy / speed : 0.0;
    Translation2d best = null;
    double bestScore = Double.POSITIVE_INFINITY;
    for (FuelBody b : floorFuel) {
      if (b.z > MAX_INTAKE_Z_M || b.x < minX || b.x > maxX) {
        continue;
      }
      double dx = b.x - pos.getX();
      double dy = b.y - pos.getY();
      double dist = Math.hypot(dx, dy);
      double headingPenalty = 0.0;
      if (speed > 0.25 && dist > 0.2) {
        double dot = (dx * dirX + dy * dirY) / dist;
        headingPenalty = (1.0 - dot) * 0.75;
      }
      double score = dist + headingPenalty;
      if (score < bestScore) {
        bestScore = score;
        best = b.xy();
      }
    }
    return best;
  }

  public List<GamePieceObservation6DoF> observeGamePieces(double timestampSec) {
    List<GamePieceObservation6DoF> out = new ArrayList<>(floorFuel.size());
    for (FuelBody b : floorFuel) {
      out.add(
          GamePieceObservation6DoF.field6DoF(
              0,
              new Pose3d(new Translation3d(b.x, b.y, b.z), new Rotation3d(b.roll, b.pitch, 0.0)),
              0.95,
              timestampSec));
    }
    return out;
  }

  public List<RobotObservation> observeOtherRobots(double elapsedSec, double timestampSec) {
    List<RobotObservation> out = new ArrayList<>(agents.size());
    for (SimAgent a : agents) {
      double heading = Math.hypot(a.vx, a.vy) > 0.1 ? Math.atan2(a.vy, a.vx) : 0.0;
      out.add(
          RobotObservation.fieldRobot(
              new Pose3d(a.pos.getX(), a.pos.getY(), 0.0, new Rotation3d(0.0, 0.0, heading)),
              a.affiliation,
              0.95,
              timestampSec));
    }
    return out;
  }

  /** Returns true if a ball is trapped behind either Tower or wedged in a tight 90-deg field corner. */
  public static boolean isUnreachablePocket(double x, double y) {
    boolean behindBlueTower = x < 1.35 && y > 2.85 && y < 5.25;
    boolean behindRedTower = x > 15.19 && y > 2.85 && y < 5.25;
    boolean tightCorner = (x < 0.18 || x > 16.36) && (y < 0.18 || y > 8.03);
    return behindBlueTower || behindRedTower || tightCorner;
  }

  private void addFuelIfClear(Translation2d pt) {
    if (!isInsideAnyStaticObstacle(pt, 0.22)) {
      floorFuel.add(new FuelBody(pt.getX(), pt.getY(), FUEL_RADIUS_M, 0.0, 0.0, 0.0));
    }
  }
}
