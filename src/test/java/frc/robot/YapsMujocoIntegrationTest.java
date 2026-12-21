// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.sim.YapsPhysicsSimulator;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructSubscriber;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.runtime.YapsWorldSnapshot;

final class YapsMujocoIntegrationTest {
  @Test
  void yapsDrivesTurnsAndPublishesLiveMujocoTelemetryToNt4() {
    YapsWorldSnapshot afterLaunch;
    YapsWorldSnapshot afterTurn;
    Pose3d ntPose;
    try (YapsPhysicsSimulator sim = new YapsPhysicsSimulator(2027L);
        StructSubscriber<Pose3d> poseSub =
            NetworkTableInstance.getDefault()
                .getTable("YAPS")
                .getStructTopic("RobotPoseBlueOrigin", Pose3d.struct)
                .subscribe(new Pose3d())) {
      sim.setRobotPose(6.0, 5.0, 0.0);
      sim.setDriveVoltages(10.0, 10.0, 10.0, 10.0);
      afterLaunch = sim.stepPeriod();
      for (int i = 1; i < 100; i++) {
        if (i == 50) {
          sim.launchFuel(2.0, 4.0, 1.0, 12.0, 0.0, 8.0, -70.0);
        }
        afterLaunch = sim.stepPeriod();
      }
      sim.setDriveVoltages(8.0, 4.0, 8.0, 4.0);
      afterTurn = sim.stepPeriod();
      for (int i = 1; i < 75; i++) {
        afterTurn = sim.stepPeriod();
      }
      ntPose = poseSub.get();

      sim.setRobotPose(5.67, 4.12, 0.0);
      sim.setDriveVoltages(0.0, 0.0, 0.0, 0.0);
      YapsWorldSnapshot afterReset = sim.stepPeriod();
      assertEquals(5.67, afterReset.robotPoseBlueOrigin().xMeters(), 0.15);
      assertEquals(4.12, afterReset.robotPoseBlueOrigin().yMeters(), 0.15);
    }

    if (YapsNativeLoader.resolveLibraryPath().isPresent()) {
      assertTrue(afterLaunch.mujocoNativeActive(), "Expected live MuJoCo 4.1.0 native bridge");
      assertTrue(
          afterTurn.robotPoseBlueOrigin().yMeters()
              < afterLaunch.robotPoseBlueOrigin().yMeters() - 0.15,
          "afterLaunch="
              + afterLaunch.robotPoseBlueOrigin()
              + " afterTurn="
              + afterTurn.robotPoseBlueOrigin());
    }
    assertTrue(afterLaunch.robotPoseBlueOrigin().xMeters() > 6.0);
    assertTrue(
        afterTurn.batteryVoltageVolts() > 6.8 && afterTurn.batteryVoltageVolts() < 12.5,
        "Unexpected Vbatt=" + afterTurn.batteryVoltageVolts());
    assertTrue(Double.isFinite(ntPose.getX()) && Math.abs(ntPose.getX()) > 0.01);
  }
}
