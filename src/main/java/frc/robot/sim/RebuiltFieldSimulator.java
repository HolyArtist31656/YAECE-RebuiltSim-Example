// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yacsim.core.physics.ArenaGamePiecePhysicsConfig;
import yacsim.core.physics.FieldOrigin;
import yacsim.core.physics.GamePieceArenaPhysicsSim;
import yacsim.core.physics.IntakeFootprintConfig;
import yacsim.core.physics.RobotBoundaryConfig;
import yaece.perception.GamePieceObservation6DoF;
import yaece.perception.RobotAffiliation;
import yaece.perception.RobotObservation;
import yaece.season.AllianceSide;
import yaece.season.SeasonConfig;
import yaece.season.StaticObstacleSpec;
import yaps.spi.SeasonFieldManifest.FieldObstacle;

/**
 * Full-field 6-robot FRC 2026 REBUILT simulator backed by YACSim's {@link
 * GamePieceArenaPhysicsSim}, {@link IntakeFootprintConfig}, and {@link RobotBoundaryConfig}.
 *
 * <ul>
 *   <li>All 3D FUEL rigid-body physics (gravity, carpet bounce restitution, rolling friction,
 *       wall/Hub/Trench bounces, elastic ball-to-ball scattering, robot-bumper bumping, parabolic
 *       shuttling, and 2.0 s Hub chute returns) delegate to {@link GamePieceArenaPhysicsSim}.
 *   <li>Multi-robot pairwise spacing and rotated-bumper wall clamping delegate to {@link
 *       RobotBoundaryConfig}.
 * </ul>
 *
 * <p>Positions are in the {@link BlueCornerFrame}, except the observations for YAECE.
 */
public final class RebuiltFieldSimulator {
  public static final double ROBOT_RADIUS_M = 0.44;
  public static final double MIN_ROBOT_SPACING_M =
      RobotBoundaryConfig.DEFAULT_MIN_ROBOT_SPACING_METERS;
  public static final double FUEL_RADIUS_M = ArenaGamePiecePhysicsConfig.DEFAULT_RADIUS_METERS;
  public static final double FIELD_LENGTH_M =
      ArenaGamePiecePhysicsConfig.DEFAULT_FIELD_LENGTH_METERS;
  public static final double FIELD_WIDTH_M = ArenaGamePiecePhysicsConfig.DEFAULT_FIELD_WIDTH_METERS;

  private static final double PICKUP_RADIUS_M = 0.85;
  private static final double MAX_INTAKE_Z_M = IntakeFootprintConfig.DEFAULT_MAX_INTAKE_Z_METERS;
  private static final double OBSTACLE_MAX_Z_M = 1.85;

  private static final Translation2d BLUE_HUB = new Translation2d(4.62, 4.03);
  private static final Translation2d RED_HUB = new Translation2d(11.92, 4.03);

  private record ObstacleRect(double minX, double minY, double maxX, double maxY) {
    boolean contains(Translation2d pt, double pad) {
      return pt.getX() >= minX - pad
          && pt.getX() <= maxX + pad
          && pt.getY() >= minY - pad
          && pt.getY() <= maxY + pad;
    }
  }

  private static final class SimAgent {
    final RobotAffiliation affiliation;
    final double maxSpeedMps;
    final int capacity;
    final boolean defender;
    final boolean shuttleSpecialist;

    /** Number of this robot in YAPS, whose starting position is the closest to {@code pos}. */
    final int yapsRobotIndex;

    Translation2d pos;
    double vx = 0.0;
    double vy = 0.0;
    int heldFuel;
    double actionCooldownSec = 0.0;
    double laneBiasY;
    int stuckTicks = 0;
    double unstuckSec = 0.0;
    double unstuckDir = 1.0;

    SimAgent(
        RobotAffiliation affiliation,
        Translation2d startPos,
        double maxSpeedMps,
        int capacity,
        int preload,
        boolean defender,
        boolean shuttleSpecialist,
        double laneBiasY,
        int yapsRobotIndex) {
      this.affiliation = affiliation;
      this.pos = startPos;
      this.maxSpeedMps = maxSpeedMps;
      this.capacity = capacity;
      this.heldFuel = preload;
      this.defender = defender;
      this.shuttleSpecialist = shuttleSpecialist;
      this.laneBiasY = laneBiasY;
      this.yapsRobotIndex = yapsRobotIndex;
    }
  }

  private final List<ObstacleRect> staticObstacles = new ArrayList<>();
  private final List<SimAgent> agents = new ArrayList<>();
  // YACS measures from the center of the field by default; this match runs in the BlueCornerFrame.
  private final ArenaGamePiecePhysicsConfig arenaConfig =
      ArenaGamePiecePhysicsConfig.builder().fieldOrigin(FieldOrigin.BLUE).build();
  private final IntakeFootprintConfig frontRollerFootprint =
      IntakeFootprintConfig.builder()
          .minLocalXMeters(0.08)
          .maxLocalXMeters(0.92)
          .halfWidthYMeters(0.46)
          .build();
  private final IntakeFootprintConfig npcPickupFootprint =
      IntakeFootprintConfig.builder()
          .minLocalXMeters(0.0)
          .maxLocalXMeters(PICKUP_RADIUS_M)
          .halfWidthYMeters(PICKUP_RADIUS_M)
          .maxIntakeZMeters(MAX_INTAKE_Z_M)
          .maxPiecesPerTick(1)
          .build();
  private final RobotBoundaryConfig robotBoundary =
      RobotBoundaryConfig.builder().fieldOrigin(FieldOrigin.BLUE).build();

  private GamePieceArenaPhysicsSim arenaPhysics;
  private YapsPhysicsSimulator yapsPhysics;
  private final java.util.Deque<double[]> yapsChuteQueue = new java.util.ArrayDeque<>();
  private int hpBlueReserve = 24, hpRedReserve = 24;
  private double nextHpActionSec = 24.0;
  private final java.util.Random hpRng = new java.util.Random(2027L);

  private int allyScoredPoints = 0;
  private int opponentScoredPoints = 0;
  private int totalFuelShuttled = 0;
  private int scatterCounter = 0;
  private double minObservedRobotSpacingMeters = Double.POSITIVE_INFINITY;
  private int staticObstaclePenetrationCount = 0;

  public RebuiltFieldSimulator(SeasonConfig season) {
    for (StaticObstacleSpec obs : season.staticObstacles()) {
      if (!obs.blocksChassis()) {
        continue;
      }
      List<Translation2d> poly =
          BlueCornerFrame.fromWpilib(season.resolvedObstaclePolygon(obs, AllianceSide.BLUE));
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
            RobotAffiliation.ALLY,
            new Translation2d(2.35, 6.20),
            4.3,
            18,
            6,
            false,
            false,
            6.6,
            2));
    agents.add(
        new SimAgent(
            RobotAffiliation.ALLY, new Translation2d(2.35, 1.85), 4.4, 18, 6, false, true, 1.5, 1));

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
            6.5,
            5));
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT,
            new Translation2d(14.15, 1.90),
            4.5,
            20,
            6,
            false,
            true,
            1.6,
            4));
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT,
            new Translation2d(11.10, 4.03),
            4.3,
            12,
            6,
            true,
            false,
            4.0,
            3));

    resetFieldFuel();
  }

  /**
   * Initializes the authentic conserved REBUILT FUEL pool: Neutral Zone center pool only (plus
   * robot preloads and finite Outpost reserves; zero random Alliance Zone floor scatter).
   */
  public void resetFieldFuel() {
    arenaPhysics = new GamePieceArenaPhysicsSim(arenaConfig);
    for (ObstacleRect r : staticObstacles) {
      arenaPhysics.addStaticObstacle(
          new GamePieceArenaPhysicsSim.ObstacleRect(
              r.minX(), r.minY(), r.maxX(), r.maxY(), OBSTACLE_MAX_Z_M));
    }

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
    scatterCounter++;
    double fracY = ((scatterCounter * 41) % 17) / 16.0;
    double speedFrac = ((scatterCounter * 29) % 13) / 12.0;
    double exitX = blueHub ? 5.38 : 11.16;
    double exitY = 3.15 + fracY * 1.75;
    double vx = (blueHub ? 1.0 : -1.0) * (1.85 + speedFrac * 1.25);
    double vy = (fracY - 0.5) * 1.6;
    if (yapsPhysics != null) {
      yapsChuteQueue.addLast(new double[] {nowSec + 2.0, exitX, exitY, vx, vy});
      return;
    }
    arenaPhysics.enqueueChuteReturn(
        nowSec, new Translation3d(exitX, exitY, 0.85), new Translation3d(vx, vy, -0.35));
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
      boolean northTrench = launchPos.getY() >= 4.03;
      double targetX = toBlueAlliance ? (2.35 + fracX * 1.20) : (12.99 + fracX * 1.20);
      double targetY = northTrench ? (6.85 + fracY * 0.65) : (0.70 + fracY * 0.65);
      Translation2d landing = resolveStaticCollisions(new Translation2d(targetX, targetY), 0.30);
      if (yapsPhysics != null) {
        double tof = 0.85,
            svx = (landing.getX() - launchPos.getX()) / tof,
            svy = (landing.getY() - launchPos.getY()) / tof;
        yapsPhysics.launchFuel(
            new Translation3d(launchPos.getX(), launchPos.getY(), 0.56),
            new Translation3d(svx, svy, (0.5 * 9.81 * tof * tof - 0.56) / tof));
      } else {
        arenaPhysics.launchParabolicArc(launchPos, 0.56, landing);
      }
      totalFuelShuttled++;
    }
  }

  /** Returns the Towers and the seals behind them. {@code RebuiltField} has the rest. */
  public List<FieldObstacle> getYapsObstacles() {
    List<FieldObstacle> out = new ArrayList<>();
    for (ObstacleRect r : staticObstacles) {
      double cx = 0.5 * (r.minX() + r.maxX());
      if (cx < 1.5 || cx > FIELD_LENGTH_M - 1.5) {
        out.add(
            FieldObstacle.standingOnCarpet(
                "tower_box_" + out.size(),
                cx,
                0.5 * (r.minY() + r.maxY()),
                0.5 * (r.maxX() - r.minX()),
                0.5 * (r.maxY() - r.minY()),
                OBSTACLE_MAX_Z_M));
      }
    }
    return out;
  }

  /**
   * Makes YAPS the physics of all robots and FUEL, and lays out the 504 FUEL.
   *
   * <p>YAPS chooses where the other five robots start, so the agents take over those positions.
   */
  public void attachYapsPhysics(YapsPhysicsSimulator yaps) {
    this.yapsPhysics = yaps;
    if (yaps == null) return;
    for (SimAgent agent : agents) {
      agent.pos = yaps.getSimPose(agent.yapsRobotIndex).getTranslation();
    }
    int idx = 0;
    for (int c = 0; c < 15 && idx < yaps.getFuelCount(); c++)
      for (int r = 0; r < 24 && idx < yaps.getFuelCount(); r++)
        yaps.placeFuel(
            idx++, new Translation3d(7.15 + c * 0.160, 2.195 + r * 0.160, FUEL_RADIUS_M + 0.005));
    for (int c = 0; c < 4 && idx < yaps.getFuelCount(); c++)
      for (int r = 0; r < 6 && idx < yaps.getFuelCount(); r++)
        yaps.placeFuel(
            idx++, new Translation3d(0.22 + c * 0.165, 5.55 + r * 0.165, FUEL_RADIUS_M + 0.005));
    for (int c = 0; c < 4 && idx < yaps.getFuelCount(); c++)
      for (int r = 0; r < 6 && idx < yaps.getFuelCount(); r++)
        yaps.placeFuel(
            idx++, new Translation3d(15.825 + c * 0.165, 1.695 + r * 0.165, FUEL_RADIUS_M + 0.005));
  }

  private Pose3d[] getActiveFuelPoses3d() {
    if (yapsPhysics == null) return arenaPhysics.getPiecePoses();
    return yapsPhysics.getFuelPoses().toArray(Pose3d[]::new);
  }

  public GamePieceArenaPhysicsSim getArenaPhysicsSim() {
    return arenaPhysics;
  }

  public RobotBoundaryConfig getRobotBoundaryConfig() {
    return robotBoundary;
  }

  public IntakeFootprintConfig getIntakeFootprintConfig() {
    return frontRollerFootprint;
  }

  public List<Translation2d> getFloorFuelPositions() {
    Pose3d[] poses = getActiveFuelPoses3d();
    List<Translation2d> out = new ArrayList<>(poses.length);
    for (Pose3d p : poses) {
      if (p.getZ() <= 0.28) {
        out.add(p.getTranslation().toTranslation2d());
      }
    }
    return out;
  }

  public int getFloorFuelCount() {
    if (yapsPhysics != null) return yapsPhysics.getFuelPoses().size();
    return arenaPhysics.getActivePieceCount();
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
    return arenaPhysics.getChuteReturnsReleased();
  }

  public int getFuelBounceCount() {
    return arenaPhysics.getBounceCount();
  }

  public int getFuelBallCollisionCount() {
    return arenaPhysics.getBallCollisionCount();
  }

  public int getFuelRobotBumpCount() {
    return arenaPhysics.getRobotBumpCount();
  }

  public int getTotalConservedFuel(int egoHeldFuel) {
    int agentHeld = 0;
    for (SimAgent a : agents) {
      agentHeld += a.heldFuel;
    }
    return arenaPhysics.getActivePieceCount()
        + egoHeldFuel
        + agentHeld
        + arenaPhysics.getQueuedChuteCount();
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

  /** Returns all reachable floor FUEL positions within {@code [minX, maxX]}. */
  public List<Translation2d> getFloorFuelPositionsInXRange(double minX, double maxX) {
    Pose3d[] poses = getActiveFuelPoses3d();
    List<Translation2d> out = new ArrayList<>(poses.length);
    for (Pose3d p : poses) {
      double x = p.getX();
      double y = p.getY();
      if (p.getZ() <= MAX_INTAKE_Z_M && x >= minX && x <= maxX && !isUnreachablePocket(x, y)) {
        out.add(new Translation2d(x, y));
      }
    }
    return out;
  }

  public Translation2d findNearestFuel(Translation2d pos) {
    return findNearestFuelInXRange(pos, 0.0, FIELD_LENGTH_M);
  }

  public Translation2d findNearestFuelInXRange(Translation2d pos, double minX, double maxX) {
    Translation2d best = null;
    double bestDist = Double.POSITIVE_INFINITY;
    for (Pose3d p : getActiveFuelPoses3d()) {
      double x = p.getX();
      double y = p.getY();
      if (p.getZ() > MAX_INTAKE_Z_M || x < minX || x > maxX || isUnreachablePocket(x, y)) {
        continue;
      }
      double d = Math.hypot(x - pos.getX(), y - pos.getY());
      if (d < bestDist) {
        bestDist = d;
        best = new Translation2d(x, y);
      }
    }
    return best;
  }

  /**
   * Directional wide-roller intake on the front of Darwin delegated to {@link
   * GamePieceArenaPhysicsSim#consumeInIntakeFootprint}.
   */
  public int consumeFuelInFrontRoller(Pose2d robotPose, int maxCount) {
    if (yapsPhysics != null)
      return yapsPhysics.collectFuelNear(
          robotPose.getX() + 0.40 * robotPose.getRotation().getCos(),
          robotPose.getY() + 0.40 * robotPose.getRotation().getSin(),
          MAX_INTAKE_Z_M,
          0.62,
          maxCount);
    return arenaPhysics.consumeInIntakeFootprint(robotPose, frontRollerFootprint, maxCount);
  }

  public boolean tryConsumeNearestFuel(Translation2d egoPos) {
    if (yapsPhysics != null)
      return yapsPhysics.collectFuelNear(egoPos.getX(), egoPos.getY(), MAX_INTAKE_Z_M, 0.58, 1) > 0;
    if (arenaPhysics.consumeInIntakeFootprint(
            new Pose2d(egoPos, new Rotation2d()), npcPickupFootprint, 1)
        > 0) {
      return true;
    }
    return arenaPhysics.consumeInIntakeFootprint(
            new Pose2d(egoPos, Rotation2d.fromRadians(Math.PI)), npcPickupFootprint, 1)
        > 0;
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
   * Resolves 6-robot rigid-body collisions via {@link RobotBoundaryConfig}, static-obstacle
   * push-out, and steps full 3D FUEL rigid-body physics via {@link GamePieceArenaPhysicsSim}.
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

    for (int iter = 0; iter < 3; iter++) {
      robotBoundary.resolveMultiRobotSpacing(xs, ys, 2);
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

    List<GamePieceArenaPhysicsSim.RobotBodyState> robotBodies = new ArrayList<>(n);
    robotBodies.add(
        new GamePieceArenaPhysicsSim.RobotBodyState(
            xs[0], ys[0], egoHeadingRad, vxs[0], vys[0], ROBOT_RADIUS_M, egoIntakeDeployed));
    for (int i = 0; i < agents.size(); i++) {
      SimAgent a = agents.get(i);
      double heading = Math.hypot(a.vx, a.vy) > 0.1 ? Math.atan2(a.vy, a.vx) : 0.0;
      robotBodies.add(
          new GamePieceArenaPhysicsSim.RobotBodyState(
              xs[i + 1], ys[i + 1], heading, vxs[i + 1], vys[i + 1], ROBOT_RADIUS_M, false));
    }
    arenaPhysics.step(dtSec, robotBodies);
    return resolvedEgo;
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
    arenaPhysics.releaseReadyChuteReturns(simTimeSec);
    if (yapsPhysics != null) {
      yapsPhysics.pollFuel();
      if (simTimeSec >= nextHpActionSec && (hpBlueReserve > 0 || hpRedReserve > 0)) {
        nextHpActionSec = simTimeSec + 6.5;
        boolean doThrow = hpRng.nextBoolean();
        if (hpBlueReserve > 0) {
          if (doThrow) {
            hpBlueReserve--;
            double tx = 4.62 - 0.18, ty = 4.035 - 0.95, tof = 0.92;
            yapsPhysics.launchFuel(
                new Translation3d(0.18, 0.95, 1.35),
                new Translation3d(
                    tx / tof + (hpRng.nextDouble() - 0.5) * 0.7,
                    ty / tof + (hpRng.nextDouble() - 0.5) * 0.7,
                    (1.75 - 1.35 + 0.5 * 9.81 * tof * tof) / tof));
          } else {
            int n = Math.min(3, hpBlueReserve);
            hpBlueReserve -= n;
            for (int k = 0; k < n; k++)
              yapsPhysics.launchFuel(
                  new Translation3d(0.20, 0.85 + 0.16 * k, 0.95),
                  new Translation3d(1.35 + 0.2 * k, 0.25, -0.2));
          }
        }
        if (hpRedReserve > 0) {
          if (doThrow) {
            hpRedReserve--;
            double tx = 11.92 - 16.36, ty = 4.035 - 7.12, tof = 0.92;
            yapsPhysics.launchFuel(
                new Translation3d(16.36, 7.12, 1.35),
                new Translation3d(
                    tx / tof + (hpRng.nextDouble() - 0.5) * 0.7,
                    ty / tof + (hpRng.nextDouble() - 0.5) * 0.7,
                    (1.75 - 1.35 + 0.5 * 9.81 * tof * tof) / tof));
          } else {
            int n = Math.min(3, hpRedReserve);
            hpRedReserve -= n;
            for (int k = 0; k < n; k++)
              yapsPhysics.launchFuel(
                  new Translation3d(16.34, 7.22 - 0.16 * k, 0.95),
                  new Translation3d(-1.35 - 0.2 * k, -0.25, -0.2));
          }
        }
      }
      while (!yapsChuteQueue.isEmpty() && yapsChuteQueue.peekFirst()[0] <= simTimeSec) {
        double[] c = yapsChuteQueue.removeFirst();
        yapsPhysics.launchFuel(
            new Translation3d(c[1], c[2], 0.85), new Translation3d(c[3], c[4], -0.35));
      }
    }

    for (SimAgent agent : agents) {
      agent.actionCooldownSec = Math.max(0.0, agent.actionCooldownSec - dtSec);
      boolean isBlue = agent.affiliation == RobotAffiliation.ALLY;
      boolean myHubActive = isBlue ? blueHubActive : redHubActive;
      Translation2d myHub = isBlue ? BLUE_HUB : RED_HUB;
      Translation2d goal;

      if (agent.defender) {
        double minDefX = simTimeSec <= 20.0 ? 8.75 : 5.8;
        double clampX = Math.max(minDefX, Math.min(10.8, egoPos.getX() + 1.1));
        double clampY = Math.max(1.1, Math.min(7.1, egoPos.getY()));
        goal = resolveStaticCollisions(new Translation2d(clampX, clampY), ROBOT_RADIUS_M + 0.24);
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
          double nMinX = (simTimeSec <= 20.0 && !isBlue) ? 8.74 : 5.2;
          double nMaxX = (simTimeSec <= 20.0 && isBlue) ? 7.80 : 11.3;
          targetFuel = findNearestFuelInXRange(agent.pos, nMinX, nMaxX);
        }
        if (targetFuel == null) {
          targetFuel = findNearestFuel(agent.pos);
        }
        goal = targetFuel != null ? targetFuel : new Translation2d(8.27, agent.laneBiasY);
      }

      Translation2d steerTarget = goal;
      if (segmentIntersectsStaticObstacle(agent.pos, goal, ROBOT_RADIUS_M + 0.24)) {
        double bypassY = agent.pos.getY() >= 4.03 ? 7.55 : 0.65;
        double midX = 0.5 * (agent.pos.getX() + goal.getX());
        steerTarget =
            resolveStaticCollisions(new Translation2d(midX, bypassY), ROBOT_RADIUS_M + 0.24);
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
        Translation2d bounded = next;
        if (simTimeSec <= 20.0) {
          double ax = isBlue ? Math.min(7.82, bounded.getX()) : Math.max(8.72, bounded.getX());
          bounded = new Translation2d(ax, bounded.getY());
        }
        if (yapsPhysics != null) {
          double cvx = agent.vx, cvy = agent.vy;
          if (agent.unstuckSec > 0.0) {
            agent.unstuckSec = Math.max(0.0, agent.unstuckSec - dtSec);
            double nx = dx / dist, ny = dy / dist;
            cvx = (-0.4 * nx - 0.9 * agent.unstuckDir * ny) * agent.maxSpeedMps;
            cvy = (-0.4 * ny + 0.9 * agent.unstuckDir * nx) * agent.maxSpeedMps;
          }
          yapsPhysics.setFieldRelativeChassisSpeeds(
              agent.yapsRobotIndex, new ChassisVelocities(cvx, cvy, 0.0));
          Translation2d simPos = yapsPhysics.getSimPose(agent.yapsRobotIndex).getTranslation();
          double moved = agent.pos.getDistance(simPos);
          if (dist > 0.35 && moved < 0.012) {
            if (++agent.stuckTicks >= 8) {
              agent.unstuckSec = 0.45;
              agent.stuckTicks = 0;
              agent.unstuckDir = -agent.unstuckDir;
            }
          } else {
            agent.stuckTicks = 0;
          }
          double rx = simPos.getX();
          if (simTimeSec <= 20.0) {
            rx = isBlue ? Math.min(7.82, rx) : Math.max(8.72, rx);
          }
          agent.pos = new Translation2d(rx, simPos.getY());
        } else {
          agent.pos = resolveStaticCollisions(bounded, ROBOT_RADIUS_M);
        }
      } else {
        agent.vx = 0.0;
        agent.vy = 0.0;
        if (yapsPhysics != null) {
          yapsPhysics.setFieldRelativeChassisSpeeds(agent.yapsRobotIndex, new ChassisVelocities());
          agent.pos = yapsPhysics.getSimPose(agent.yapsRobotIndex).getTranslation();
        }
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

  private int countFuelNear(Translation2d center, double radius) {
    int count = 0;
    for (Pose3d p : getActiveFuelPoses3d()) {
      if (Math.hypot(p.getX() - center.getX(), p.getY() - center.getY()) <= radius) {
        count++;
      }
    }
    return count;
  }

  public boolean hasFuelNear(Translation2d target, double radiusMeters) {
    if (target == null) {
      return false;
    }
    for (Pose3d p : getActiveFuelPoses3d()) {
      if (p.getZ() <= MAX_INTAKE_Z_M
          && Math.hypot(p.getX() - target.getX(), p.getY() - target.getY()) <= radiusMeters) {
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
    for (Pose3d p : getActiveFuelPoses3d()) {
      double x = p.getX();
      double y = p.getY();
      if (p.getZ() > MAX_INTAKE_Z_M || x < minX || x > maxX || isUnreachablePocket(x, y)) {
        continue;
      }
      double dx = x - pos.getX();
      double dy = y - pos.getY();
      double dist = Math.hypot(dx, dy);
      double headingPenalty = 0.0;
      if (speed > 0.25 && dist > 0.2) {
        double dot = (dx * dirX + dy * dirY) / dist;
        headingPenalty = (1.0 - dot) * 0.75;
      }
      double score = dist + headingPenalty;
      if (score < bestScore) {
        bestScore = score;
        best = new Translation2d(x, y);
      }
    }
    return best;
  }

  private double beliefNeutralNorth = 180.0;
  private double beliefNeutralSouth = 180.0;
  private double lastBeliefTimeSec = 0.0;

  public void reportSelfScoredFuel(int count) {
    if (count > 0) {
      beliefNeutralNorth = Math.min(200.0, beliefNeutralNorth + 0.5 * count);
      beliefNeutralSouth = Math.min(200.0, beliefNeutralSouth + 0.5 * count);
    }
  }

  /** Returns the visible FUEL for YAECE, in the field frame of WPILib 2027. */
  public List<GamePieceObservation6DoF> observeGamePieces(double timestampSec) {
    Pose3d[] poses = getActiveFuelPoses3d();
    if (yapsPhysics == null) {
      List<GamePieceObservation6DoF> out = new ArrayList<>(poses.length);
      for (Pose3d pose : poses) {
        out.add(observe(pose, 0.95, timestampSec));
      }
      return out;
    }
    Pose2d egoPose = yapsPhysics.getSimPose(0);
    double rx = egoPose.getX(), ry = egoPose.getY();
    double dtB = Math.max(0.0, Math.min(0.5, timestampSec - lastBeliefTimeSec));
    lastBeliefTimeSec = timestampSec;
    beliefNeutralNorth = Math.max(0.0, beliefNeutralNorth - 1.1 * dtB);
    beliefNeutralSouth = Math.max(0.0, beliefNeutralSouth - 1.1 * dtB);

    List<Pose3d> localVis = new ArrayList<>();
    List<Pose3d> dsVis = new ArrayList<>();
    for (Pose3d p : poses) {
      double x = p.getX(), y = p.getY(), z = p.getZ();
      if (z > 0.60 || x > 11.92) continue;
      if (Math.hypot(x - rx, y - ry) <= 6.0 && !isOccludedByHub(rx, ry, x, y)) {
        localVis.add(p);
      } else if (x <= 4.62 && !isOccludedByHub(0.0, 4.035, x, y)) {
        dsVis.add(p);
      }
    }
    localVis.sort(
        java.util.Comparator.comparingDouble(p -> Math.hypot(p.getX() - rx, p.getY() - ry)));
    dsVis.sort(java.util.Comparator.comparingDouble(p -> Math.hypot(p.getX() - rx, p.getY() - ry)));

    List<GamePieceObservation6DoF> out = new ArrayList<>(38);
    int allianceVis = 0, seenNorth = 0, seenSouth = 0;
    int localCap = Math.min(24, localVis.size());
    for (int i = 0; i < localCap; i++) {
      Pose3d p = localVis.get(i);
      out.add(observe(p, 0.95, timestampSec));
      if (p.getX() <= 4.62) allianceVis++;
      else if (p.getY() >= 4.035) seenNorth++;
      else seenSouth++;
    }
    int dsCap = Math.min(12, dsVis.size());
    for (int i = 0; i < dsCap; i++) {
      Pose3d p = dsVis.get(i);
      out.add(observe(p, 0.90, timestampSec));
      allianceVis++;
    }
    if (Math.hypot(rx - 8.27, ry - 5.65) <= 5.5) {
      beliefNeutralNorth = 0.85 * beliefNeutralNorth + 0.15 * Math.min(180.0, seenNorth * 4.0);
    }
    if (Math.hypot(rx - 8.27, ry - 2.40) <= 5.5) {
      beliefNeutralSouth = 0.85 * beliefNeutralSouth + 0.15 * Math.min(180.0, seenSouth * 4.0);
    }
    double maxNeutralBelief = Math.max(beliefNeutralNorth, beliefNeutralSouth);
    if (allianceVis <= 4 || maxNeutralBelief >= 3.0 * allianceVis + 6.0) {
      boolean preferNorth = beliefNeutralNorth >= beliefNeutralSouth;
      if ((preferNorth && seenNorth == 0) || (!preferNorth && seenSouth == 0)) {
        Pose3d frontier =
            new Pose3d(
                6.20,
                preferNorth ? 5.65 : 2.40,
                FUEL_RADIUS_M,
                new org.wpilib.math.geometry.Rotation3d());
        out.add(observe(frontier, 0.65, timestampSec));
      }
    }
    return out;
  }

  private static GamePieceObservation6DoF observe(
      Pose3d pose, double confidence, double timestampSec) {
    return GamePieceObservation6DoF.field6DoF(
        0, BlueCornerFrame.toWpilib(pose), confidence, timestampSec);
  }

  private static boolean isOccludedByHub(double x1, double y1, double x2, double y2) {
    return segmentIntersectsAabb(x1, y1, x2, y2, 4.04, 3.455, 5.20, 4.615)
        || segmentIntersectsAabb(x1, y1, x2, y2, 11.34, 3.455, 12.50, 4.615);
  }

  private static boolean segmentIntersectsAabb(
      double x1,
      double y1,
      double x2,
      double y2,
      double minX,
      double minY,
      double maxX,
      double maxY) {
    double dx = x2 - x1, dy = y2 - y1, tMin = 0.0, tMax = 1.0;
    if (Math.abs(dx) < 1e-9) {
      if (x1 < minX || x1 > maxX) return false;
    } else {
      double t1 = (minX - x1) / dx, t2 = (maxX - x1) / dx;
      tMin = Math.max(tMin, Math.min(t1, t2));
      tMax = Math.min(tMax, Math.max(t1, t2));
      if (tMin > tMax) return false;
    }
    if (Math.abs(dy) < 1e-9) {
      if (y1 < minY || y1 > maxY) return false;
    } else {
      double t1 = (minY - y1) / dy, t2 = (maxY - y1) / dy;
      tMin = Math.max(tMin, Math.min(t1, t2));
      tMax = Math.min(tMax, Math.max(t1, t2));
      if (tMin > tMax) return false;
    }
    return true;
  }

  /** Returns the other robots for YAECE, in the field frame of WPILib 2027. */
  public List<RobotObservation> observeOtherRobots(double elapsedSec, double timestampSec) {
    List<RobotObservation> out = new ArrayList<>(agents.size());
    for (SimAgent a : agents) {
      double heading = Math.hypot(a.vx, a.vy) > 0.1 ? Math.atan2(a.vy, a.vx) : 0.0;
      out.add(
          RobotObservation.fieldRobot(
              BlueCornerFrame.toWpilib(
                  new Pose3d(a.pos.getX(), a.pos.getY(), 0.0, new Rotation3d(0.0, 0.0, heading))),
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
    boolean tightCorner = (x < 0.32 || x > 16.22) && (y < 0.32 || y > 7.89);
    return behindBlueTower || behindRedTower || tightCorner;
  }

  private void addFuelIfClear(Translation2d pt) {
    if (!isInsideAnyStaticObstacle(pt, 0.22)) {
      arenaPhysics.spawnFloorPiece(pt);
    }
  }
}
