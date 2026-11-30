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
 * Full-field 6-robot FRC 2026 REBUILT simulator with ~120 floor FUEL pieces, continuous Outpost
 * resupply, and fast (4.2-4.8 m/s) game-playing allies and opponents that actively gather FUEL,
 * score at their Hubs, play corridor defense, and track live alliance and opponent scores.
 */
public final class RebuiltFieldSimulator {
  private static final double FUEL_Z = 0.075;
  private static final double PICKUP_RADIUS_M = 0.85;
  private static final double ROBOT_OBSTACLE_CLEARANCE_M = 0.48;
  private static final int MIN_FLOOR_FUEL_BEFORE_RESUPPLY = 80;
  private static final Translation2d BLUE_HUB = new Translation2d(4.62, 4.03);
  private static final Translation2d RED_HUB = new Translation2d(11.92, 4.03);
  private static final Translation2d RED_TOWER_CLIMB = new Translation2d(15.20, 4.03);

  private static final class SimAgent {
    final RobotAffiliation affiliation;
    final double maxSpeedMps;
    final int capacity;
    final boolean defender;
    final boolean climbsEndgame;
    Translation2d pos;
    double vx = 0.0;
    double vy = 0.0;
    int heldFuel;
    double shootCooldown = 0.0;

    SimAgent(
        RobotAffiliation affiliation,
        Translation2d start,
        double maxSpeedMps,
        int capacity,
        int preload,
        boolean defender,
        boolean climbsEndgame) {
      this.affiliation = affiliation;
      this.pos = start;
      this.maxSpeedMps = maxSpeedMps;
      this.capacity = capacity;
      this.heldFuel = preload;
      this.defender = defender;
      this.climbsEndgame = climbsEndgame;
    }
  }

  private final SeasonConfig season;
  private final List<Translation2d> floorFuel = new ArrayList<>();
  private final List<SimAgent> agents = new ArrayList<>();
  private int allyScoredPoints = 0;
  private int opponentScoredPoints = 0;
  private int resupplyCounter = 0;

  public RebuiltFieldSimulator() {
    this(SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json"));
  }

  public RebuiltFieldSimulator(SeasonConfig season) {
    this.season = season;
    resetFieldFuel();
    resetAgents();
  }

  public void resetFieldFuel() {
    floorFuel.clear();
    // Dense Neutral Zone FUEL field (~84 pieces)
    for (int ix = 0; ix < 12; ix++) {
      double x = 6.20 + ix * 0.36;
      for (int iy = 0; iy < 7; iy++) {
        double y = 1.35 + iy * 0.90 + ((ix % 2) * 0.20);
        addFuelIfClear(new Translation2d(x, y));
      }
    }
    // Blue & Red Alliance Zone staging + Depot FUEL (~36 pieces)
    for (int iy = 0; iy < 6; iy++) {
      double y = 1.30 + iy * 1.10;
      addFuelIfClear(new Translation2d(2.35, y));
      addFuelIfClear(new Translation2d(3.25, y));
      addFuelIfClear(new Translation2d(13.25, y));
      addFuelIfClear(new Translation2d(14.15, y));
    }
    for (int k = 0; k < 6; k++) {
      addFuelIfClear(new Translation2d(1.25, 1.50 + k * 0.45));
      addFuelIfClear(new Translation2d(15.25, 1.50 + k * 0.45));
    }
  }

  private void resetAgents() {
    agents.clear();
    allyScoredPoints = 0;
    opponentScoredPoints = 0;
    // 2 Blue Allies (fast game-playing cyclers)
    agents.add(
        new SimAgent(
            RobotAffiliation.ALLY, new Translation2d(2.4, 6.2), 4.3, 18, 6, false, false));
    agents.add(
        new SimAgent(
            RobotAffiliation.ALLY, new Translation2d(2.4, 1.9), 4.4, 18, 6, false, false));
    // 3 Red Opponents (254 scorer, 1678 endgame specialist, 9999 corridor defender)
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT, new Translation2d(14.0, 5.8), 4.8, 24, 8, false, false));
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT, new Translation2d(14.0, 2.2), 4.5, 20, 8, false, true));
    agents.add(
        new SimAgent(
            RobotAffiliation.OPPONENT, new Translation2d(12.2, 4.6), 4.3, 12, 4, true, false));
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

  /** Returns the nearest floor FUEL coordinate to {@code pos}, or null if empty. */
  public Translation2d findNearestFuel(Translation2d pos) {
    Translation2d best = null;
    double bestDist = Double.POSITIVE_INFINITY;
    for (Translation2d pt : floorFuel) {
      double d = pt.getDistance(pos);
      if (d < bestDist) {
        bestDist = d;
        best = pt;
      }
    }
    return best;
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
      ensureFieldResupply();
      return true;
    }
    return false;
  }

  /** Steps all 5 simulated allies and opponents at realistic 4.2-4.8 m/s match speeds. */
  public void stepAgents(
      double dtSec,
      double elapsedSec,
      Translation2d egoPos,
      boolean blueHubActive,
      boolean redHubActive) {
    if (dtSec <= 0.0) {
      return;
    }
    for (SimAgent agent : agents) {
      if (agent.shootCooldown > 0.0) {
        agent.shootCooldown = Math.max(0.0, agent.shootCooldown - dtSec);
      }
      boolean isBlue = agent.affiliation == RobotAffiliation.ALLY;
      boolean myHubActive = isBlue ? blueHubActive : redHubActive;
      Translation2d myHub = isBlue ? BLUE_HUB : RED_HUB;

      Translation2d goal;
      if (agent.climbsEndgame && elapsedSec >= 132.0) {
        goal = RED_TOWER_CLIMB;
      } else if (agent.defender && elapsedSec >= 20.0 && elapsedSec < 140.0) {
        // Actively shadow/block the midfield corridor ahead of ego robot to test replanning
        double blockX = Math.max(5.5, Math.min(11.5, egoPos.getX() + 1.9));
        double blockY = Math.max(1.2, Math.min(7.0, egoPos.getY()));
        goal = new Translation2d(blockX, blockY);
      } else if (agent.heldFuel >= Math.max(4, agent.capacity / 2) && myHubActive) {
        double shootX = isBlue ? 3.1 : 13.4;
        double shootY = agent.pos.getY() > 4.0 ? 5.2 : 2.8;
        goal = new Translation2d(shootX, shootY);
      } else {
        Translation2d nearest = findNearestFuel(agent.pos);
        goal = nearest != null ? nearest : new Translation2d(8.2, 4.0);
      }

      Translation2d safeGoal = pushOutsideObstacles(goal);
      double dx = safeGoal.getX() - agent.pos.getX();
      double dy = safeGoal.getY() - agent.pos.getY();
      double dist = Math.hypot(dx, dy);
      if (dist > 0.05) {
        double step = Math.min(dist, agent.maxSpeedMps * dtSec);
        Translation2d next =
            pushOutsideObstacles(
                new Translation2d(
                    agent.pos.getX() + (dx / dist) * step, agent.pos.getY() + (dy / dist) * step));
        agent.vx = (next.getX() - agent.pos.getX()) / dtSec;
        agent.vy = (next.getY() - agent.pos.getY()) / dtSec;
        agent.pos = next;
      } else {
        agent.vx = 0.0;
        agent.vy = 0.0;
      }

      // Gather nearby floor FUEL
      if (agent.heldFuel < agent.capacity && tryConsumeNearestFuel(agent.pos)) {
        agent.heldFuel++;
      }

      // Shoot on the move when within 4.5 m of active Hub
      if (myHubActive
          && agent.heldFuel > 0
          && agent.shootCooldown <= 0.0
          && agent.pos.getDistance(myHub) <= 4.5) {
        agent.heldFuel--;
        agent.shootCooldown = 0.35;
        if (isBlue) {
          allyScoredPoints++;
        } else {
          opponentScoredPoints++;
        }
      }
    }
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

  /** Returns live poses of all 5 simulated allies and opponents. */
  public List<RobotObservation> observeOtherRobots(double elapsedSec, double timestampSec) {
    List<RobotObservation> robots = new ArrayList<>(agents.size());
    for (SimAgent agent : agents) {
      double heading =
          Math.hypot(agent.vx, agent.vy) > 0.1 ? Math.atan2(agent.vy, agent.vx) : 0.0;
      robots.add(
          RobotObservation.fieldRobot(
              new Pose3d(
                  agent.pos.getX(), agent.pos.getY(), 0.0, new Rotation3d(0.0, 0.0, heading)),
              agent.affiliation,
              0.95,
              timestampSec));
    }
    return robots;
  }

  /** Returns live opponent positions for dynamic YAPL obstacle inflation and CBF filtering. */
  public List<Translation2d> getOpponentPositions() {
    List<Translation2d> out = new ArrayList<>(3);
    for (SimAgent agent : agents) {
      if (agent.affiliation == RobotAffiliation.OPPONENT) {
        out.add(agent.pos);
      }
    }
    return out;
  }

  private void ensureFieldResupply() {
    if (floorFuel.size() >= MIN_FLOOR_FUEL_BEFORE_RESUPPLY) {
      return;
    }
    for (int i = 0; i < 6; i++) {
      int k = resupplyCounter++;
      double x = 6.5 + (k % 8) * 0.45;
      double y = 1.4 + ((k * 3) % 7) * 0.85;
      addFuelIfClear(new Translation2d(x, y));
    }
  }

  private void addFuelIfClear(Translation2d pt) {
    Translation2d clear = pushOutsideObstacles(pt);
    if (clear.getDistance(pt) < 0.01) {
      floorFuel.add(pt);
    }
  }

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
