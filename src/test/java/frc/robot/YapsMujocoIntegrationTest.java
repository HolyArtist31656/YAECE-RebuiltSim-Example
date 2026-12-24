// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;
import static org.wpilib.units.Units.Volts;

import frc.robot.sim.BlueCornerFrame;
import frc.robot.sim.RebuiltFieldSimulator;
import frc.robot.sim.YapsPhysicsSimulator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructSubscriber;
import org.wpilib.units.measure.Voltage;
import yaece.season.SeasonConfig;
import yaps.core.field.AllianceColor;
import yaps.core.nativebridge.NativeLibraryLoader;

final class YapsMujocoIntegrationTest {
  private static final Translation3d AT_REST = new Translation3d();

  @Test
  void yapsDrivesTurnsAndPublishesLiveMujocoTelemetryToNt4() {
    Pose2d afterLaunch;
    Pose2d afterTurn;
    double afterTurnVolts;
    boolean nativeActive;
    Pose3d ntPose;
    try (YapsPhysicsSimulator sim = new YapsPhysicsSimulator(2027L);
        StructSubscriber<Pose3d> poseSub =
            NetworkTableInstance.getDefault()
                .getTable("YAPS")
                .getStructTopic("RobotPoseCenterRed", Pose3d.struct)
                .subscribe(new Pose3d())) {
      sim.setSimPose(new Pose2d(6.0, 5.0, new Rotation2d()));
      drive(sim, 10.0, 10.0);
      for (int i = 0; i < 100; i++) {
        if (i == 50) {
          sim.launchShot(
              new Translation3d(2.0, 4.0, 1.0), new Translation3d(12.0, 0.0, 8.0), -70.0);
        }
        sim.stepPeriod();
      }
      afterLaunch = sim.getSimPose(0);
      nativeActive = sim.isNativePhysicsActive();
      drive(sim, 8.0, 4.0);
      for (int i = 0; i < 75; i++) {
        sim.stepPeriod();
      }
      afterTurn = sim.getSimPose(0);
      afterTurnVolts = sim.getBatteryVoltage().in(Volts);
      ntPose = poseSub.get();
      assertPoseEquals(
          BlueCornerFrame.toWpilib(sim.getSimPose3d(0)),
          ntPose,
          "RobotPoseCenterRed must be the simulated pose");

      sim.setSimPose(new Pose2d(5.67, 4.12, new Rotation2d()));
      drive(sim, 0.0, 0.0);
      sim.stepPeriod();
      assertEquals(5.67, sim.getSimPose(0).getX(), 0.15);
      assertEquals(4.12, sim.getSimPose(0).getY(), 0.15);
    }

    if (NativeLibraryLoader.resolveLibraryPath().isPresent()) {
      assertTrue(nativeActive, "Expected live MuJoCo 4.1.0 native bridge");
      assertTrue(
          afterTurn.getY() < afterLaunch.getY() - 0.15,
          "afterLaunch=" + afterLaunch + " afterTurn=" + afterTurn);
    }
    assertTrue(afterLaunch.getX() > 6.0);
    assertTrue(afterTurnVolts > 6.8 && afterTurnVolts < 12.5, "Unexpected Vbatt=" + afterTurnVolts);
    assertTrue(Double.isFinite(ntPose.getX()) && Math.abs(ntPose.getX()) > 0.01);
  }

  @Test
  void telemetryKeepsEveryTopicNameOfTheOldPublisher() {
    NetworkTable table = NetworkTableInstance.getDefault().getTable("YAPS");
    try (YapsPhysicsSimulator sim = new YapsPhysicsSimulator(2027L)) {
      sim.placeFuel(0, new Translation3d(8.27, 2.0, 0.08));
      sim.stepPeriod();
      Set<String> topics = new HashSet<>();
      table.getTopics().forEach(topic -> topics.add(topic.getName().replace("/YAPS/", "")));
      for (String name :
          List.of(
              "RobotPoseCenterRed",
              "NpcRobotPosesCenterRed",
              "RobotComponentPoses",
              "GamePiecesCenterRed",
              "ProjectilesCenterRed",
              "FlexingFieldPanelsCenterRed",
              "MaxPerimeterFlexMm",
              "MaxFunnelFlexDeg",
              "BatteryVoltageVolts",
              "SupplyCurrentAmps",
              "PeakMotorTempCelsius",
              "ActiveContacts",
              "MujocoNativeActive")) {
        assertTrue(topics.contains(name), "Missing YAPS/" + name + " in " + topics);
      }
    }
  }

  @Test
  void hubsCountFuelPerAllianceAndLostFuelReturnsToThePool() {
    assumeTrue(NativeLibraryLoader.resolveLibraryPath().isPresent(), "FUEL only falls with MuJoCo");
    try (YapsPhysicsSimulator sim = new YapsPhysicsSimulator(2027L)) {
      assertTrue(sim.launchFuel(new Translation3d(4.62, 4.035, 2.0), AT_REST));
      assertTrue(sim.launchFuel(new Translation3d(11.92, 4.035, 2.0), AT_REST));
      assertTrue(sim.launchFuel(new Translation3d(11.92, 4.035, 2.4), AT_REST));
      assertTrue(sim.launchFuel(new Translation3d(8.27, -1.0, 1.0), AT_REST));
      assertEquals(4, sim.getFuelPoses().size());
      for (int i = 0; i < 100; i++) {
        sim.stepPeriod();
        sim.pollFuel();
      }
      assertEquals(1, sim.getHubCaptures(AllianceColor.BLUE));
      assertEquals(2, sim.getHubCaptures(AllianceColor.RED));
      assertEquals(1, sim.getOutOfBoundsFuel());
      assertEquals(0, sim.getFuelPoses().size());
    }
  }

  @Test
  void collectingFuelParksOnlyTheReachableOnesAndLaunchReusesThem() {
    try (YapsPhysicsSimulator sim = new YapsPhysicsSimulator(2027L)) {
      // Gaps in the numbering prove that poses are matched to the right FUEL.
      sim.placeFuel(1, new Translation3d(3.0, 2.0, 0.08));
      sim.placeFuel(4, new Translation3d(8.0, 2.0, 0.08));
      sim.placeFuel(7, new Translation3d(8.2, 2.0, 0.08));
      sim.placeFuel(9, new Translation3d(8.1, 2.0, 1.50));

      assertEquals(1, sim.collectFuelNear(8.1, 2.0, 0.28, 0.5, 1));
      assertEquals(1, sim.collectFuelNear(8.1, 2.0, 0.28, 0.5, 5));
      assertEquals(0, sim.collectFuelNear(8.1, 2.0, 0.28, 0.5, 5));
      assertEquals(
          List.of(new Translation3d(3.0, 2.0, 0.08), new Translation3d(8.1, 2.0, 1.50)),
          sim.getFuelPoses().stream().map(Pose3d::getTranslation).toList());

      for (int i = 2; i < YapsPhysicsSimulator.FUEL_POOL_SIZE; i++) {
        assertTrue(sim.launchFuel(new Translation3d(8.27, 6.0, 1.0), AT_REST), "launch " + i);
      }
      assertFalse(sim.launchFuel(new Translation3d(8.27, 6.0, 1.0), AT_REST));
    }
  }

  @Test
  void agentsTakeOverTheStartingPositionsOfTheirYapsRobots() {
    RebuiltFieldSimulator field =
        new RebuiltFieldSimulator(
            SeasonConfig.fromClasspathResource("/yaece/seasons/season_2026_rebuilt.json"));
    List<Translation2d> planned = field.getAllOtherRobotPositions();
    try (YapsPhysicsSimulator sim = new YapsPhysicsSimulator(2027L, field.getYapsObstacles())) {
      field.attachYapsPhysics(sim);
      List<Translation2d> actual = field.getAllOtherRobotPositions();
      Set<Translation2d> robots = new HashSet<>();
      for (int robot = 1; robot < YapsPhysicsSimulator.ROBOT_COUNT; robot++) {
        robots.add(sim.getSimPose(robot).getTranslation());
      }
      assertEquals(robots, new HashSet<>(actual), "Each agent needs its own YAPS robot");
      for (int agent = 0; agent < 4; agent++) {
        assertEquals(0.0, planned.get(agent).getDistance(actual.get(agent)), 0.6);
      }
      assertTrue(actual.get(4).getX() > 12.5, "The defender must start behind the red Hub");
      assertEquals(YapsPhysicsSimulator.FUEL_POOL_SIZE - 96, sim.getFuelPoses().size());
    }
  }

  private static void assertPoseEquals(Pose3d expected, Pose3d actual, String message) {
    assertEquals(
        0.0, expected.getTranslation().getDistance(actual.getTranslation()), 1e-9, message);
    double turn = expected.getRotation().relativeTo(actual.getRotation()).getAngle();
    assertEquals(0.0, Math.sin(turn / 2.0), 1e-6, message);
  }

  private static void drive(YapsPhysicsSimulator sim, double leftVolts, double rightVolts) {
    Voltage left = Volts.of(leftVolts);
    Voltage right = Volts.of(rightVolts);
    sim.setDriveVoltages(left, right, left, right);
  }
}
