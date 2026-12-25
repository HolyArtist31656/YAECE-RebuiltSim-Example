// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.sim.RebuiltFieldSimulator;
import frc.robot.sim.YacSim3dVisualizer;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import yacsim.core.physics.FieldOrigin;
import yacsim.core.physics.GamePieceArenaPhysicsSim;
import yacsim.core.physics.RobotBoundaryConfig;
import yaece.season.AllianceSide;

/**
 * The simulated match runs in the blue-corner frame, but YACS measures from the center of the field
 * unless it is told otherwise. Then its red wall stands at midfield, and half of the field is outside.
 */
class BlueFieldOriginTest {
  private static RebuiltFieldSimulator newField() {
    return new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, false).getFieldSim();
  }

  @Test
  void robotsAreKeptInsideTheWallsOfTheBlueCornerFrame() {
    RobotBoundaryConfig walls = newField().getRobotBoundaryConfig();
    assertEquals(FieldOrigin.BLUE, walls.fieldOrigin());

    // A robot near the red wall is on the field and stays where it is.
    Translation2d nearRedWall = new Translation2d(15.0, 7.0);
    assertEquals(nearRedWall, walls.clampInsideWalls(nearRedWall, 0.0, 0.0));

    Translation2d behindBlueWall = walls.clampInsideWalls(new Translation2d(-1.0, -1.0), 0.0, 0.0);
    assertTrue(behindBlueWall.getX() > 0.0 && behindBlueWall.getY() > 0.0, "" + behindBlueWall);
  }

  @Test
  void restingFuelNearTheRedWallStaysThere() {
    GamePieceArenaPhysicsSim arena =
        new GamePieceArenaPhysicsSim(newField().getArenaPhysicsSim().getConfig());
    assertEquals(FieldOrigin.BLUE, arena.getConfig().fieldOrigin());

    arena.spawnFloorPiece(new Translation2d(15.0, 7.0));
    for (int i = 0; i < 50; i++) arena.step(0.02, List.of());

    Pose3d piece = arena.getPiecePoses()[0];
    assertEquals(15.0, piece.getX(), 1e-6);
    assertEquals(7.0, piece.getY(), 1e-6);
  }

  @Test
  void shotsAimAtTheBlueHubInTheWpilibFrame() throws Exception {
    Path assetsDir = Path.of("src", "main", "deploy", "yacsim", "rebuilt3d");
    try (YacSim3dVisualizer yacSim = new YacSim3dVisualizer(assetsDir, false)) {
      // The blue Hub of the field file is at (4.6, 4.1) m from the blue corner. In WPILib's frame X
      // points at the blue wall, so the Hub is on the positive side.
      Translation3d hub = yacSim.getScoringTargetCenter();
      assertEquals(16.54 / 2.0 - 4.6, hub.getX(), 1e-9);
      assertEquals(8.07 / 2.0 - 4.1, hub.getY(), 1e-9);
    }
  }
}
