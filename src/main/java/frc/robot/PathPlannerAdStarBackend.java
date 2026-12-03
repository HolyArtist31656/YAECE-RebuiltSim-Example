// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import frc.robot.sim.RebuiltFieldSimulator;
import frc.robot.subsystems.SimSwerveSubsystem;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;
import yaece.season.AllianceSide;
import yaece.season.SeasonConfig;
import yaece.season.StaticObstacleSpec;

/**
 * Wraps PathPlanner's real {@link LocalADStar} pathfinder using a {@code navgrid.json} generated
 * from the exact same {@link SeasonConfig} chassis-blocking obstacles used by YAPL's {@code
 * NavGrid}.
 */
public final class PathPlannerAdStarBackend {
  private static final double NODE_SIZE_M = 0.20;
  private static final double OBSTACLE_INFLATION_M = 0.36;
  private static final PathConstraints DARWIN_CONSTRAINTS =
      new PathConstraints(
          SimSwerveSubsystem.DARWIN_MAX_LINEAR_MPS,
          6.0,
          SimSwerveSubsystem.DARWIN_MAX_ANGULAR_RAD_PER_SEC,
          12.0);

  private final LocalADStar adStar;

  public PathPlannerAdStarBackend(SeasonConfig season) {
    ensureNavGridFile(season);
    this.adStar = new LocalADStar();
  }

  public List<Translation2d> plan(
      Translation2d start,
      Translation2d goal,
      List<Translation2d> dynamicObstacles,
      double inflationMeters) {
    if (start.getDistance(goal) < 0.30) {
      return List.of(start, goal);
    }
    List<Pair<Translation2d, Translation2d>> obsPairs = new ArrayList<>(dynamicObstacles.size());
    for (Translation2d opp : dynamicObstacles) {
      if (opp.getDistance(start) > 0.90 && opp.getDistance(goal) > 0.90) {
        obsPairs.add(
            Pair.of(
                new Translation2d(opp.getX() - inflationMeters, opp.getY() - inflationMeters),
                new Translation2d(opp.getX() + inflationMeters, opp.getY() + inflationMeters)));
      }
    }
    adStar.setDynamicObstacles(obsPairs, start);
    adStar.setStartPosition(start);
    adStar.setGoalPosition(goal);

    long deadlineNs = System.nanoTime() + 15_000_000L;
    while (!adStar.isNewPathAvailable() && System.nanoTime() < deadlineNs) {
      try {
        Thread.sleep(1L);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        break;
      }
    }

    PathPlannerPath ppPath =
        adStar.getCurrentPath(DARWIN_CONSTRAINTS, new GoalEndState(0.0, new Rotation2d()));
    if (ppPath == null) {
      return List.of(start, goal);
    }
    List<PathPoint> points = ppPath.getAllPathPoints();
    if (points == null || points.isEmpty()) {
      return List.of(start, goal);
    }

    List<Translation2d> waypoints = new ArrayList<>();
    waypoints.add(start);
    Translation2d lastKept = start;
    for (PathPoint pt : points) {
      if (pt.position.getDistance(lastKept) >= 0.35) {
        waypoints.add(pt.position);
        lastKept = pt.position;
      }
    }
    if (lastKept.getDistance(goal) > 0.15) {
      waypoints.add(goal);
    }
    return waypoints;
  }

  /**
   * Writes {@code src/main/deploy/pathplanner/navgrid.json} matching the exact REBUILT static
   * obstacles so PathPlanner's {@link LocalADStar} and YAPL's {@code NavGrid} share the same map.
   */
  public static void ensureNavGridFile(SeasonConfig season) {
    Path navGridPath = Path.of("src", "main", "deploy", "pathplanner", "navgrid.json");
    List<double[]> rects = new ArrayList<>();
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
      rects.add(
          new double[] {
            minX - OBSTACLE_INFLATION_M,
            minY - OBSTACLE_INFLATION_M,
            maxX + OBSTACLE_INFLATION_M,
            maxY + OBSTACLE_INFLATION_M
          });
    }
    // Same Tower narrow-pocket seals used by YAPL's NavGrid
    rects.add(new double[] {0.0, 3.05 - 0.32, 1.15 + 0.32, 5.05 + 0.32});
    rects.add(new double[] {15.39 - 0.32, 3.05 - 0.32, 16.54, 5.05 + 0.32});

    try {
      Files.createDirectories(navGridPath.getParent());
      int cols = (int) Math.ceil(RebuiltFieldSimulator.FIELD_LENGTH_M / NODE_SIZE_M);
      int rows = (int) Math.ceil(RebuiltFieldSimulator.FIELD_WIDTH_M / NODE_SIZE_M);
      StringBuilder sb = new StringBuilder(rows * cols * 6 + 256);
      sb.append("{\n");
      sb.append("  \"field_size\": {\n");
      sb.append("    \"x\": ").append(RebuiltFieldSimulator.FIELD_LENGTH_M).append(",\n");
      sb.append("    \"y\": ").append(RebuiltFieldSimulator.FIELD_WIDTH_M).append("\n");
      sb.append("  },\n");
      sb.append("  \"nodeSizeMeters\": ").append(NODE_SIZE_M).append(",\n");
      sb.append("  \"grid\": [\n");
      for (int r = 0; r < rows; r++) {
        double y = (r + 0.5) * NODE_SIZE_M;
        sb.append("    [");
        for (int c = 0; c < cols; c++) {
          double x = (c + 0.5) * NODE_SIZE_M;
          boolean blocked = false;
          for (double[] rect : rects) {
            if (x >= rect[0] && x <= rect[2] && y >= rect[1] && y <= rect[3]) {
              blocked = true;
              break;
            }
          }
          if (c > 0) {
            sb.append(',');
          }
          sb.append(blocked ? "true" : "false");
        }
        sb.append(r < rows - 1 ? "],\n" : "]\n");
      }
      sb.append("  ]\n");
      sb.append("}\n");
      Files.writeString(navGridPath, sb.toString(), StandardCharsets.UTF_8);
    } catch (IOException e) {
      throw new IllegalStateException("Failed to generate PathPlanner navgrid.json", e);
    }
  }
}
