// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Elite2027FullStackDemo.EliteCycleSummary;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaece.bridges.CoprocessorLinkWatchdog;
import yaece.bridges.CoprocessorLinkWatchdog.LinkState;
import yaece.world.HardwareStampedParams;
import yaece.world.PreMatchSelfTest;
import yaece.world.PreMatchSelfTest.Inputs;
import yaece.world.PreMatchSelfTest.Report;
import yaece.world.PreMatchSelfTest.Severity;
import yaece.world.ShadowPoseComparator;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.control.CoupledSwerveAccelLimiter;

final class FullMatch160sSoakTest {

  @Test
  void preMatchSelfTestAnd160SecondBlueRedSoakStayDeterministic() {
    HardwareStampedParams hw =
        new HardwareStampedParams("comp-2027", Map.of("FL", 0.250, "FR", -0.125), 0.001);
    CoprocessorLinkWatchdog wd = new CoprocessorLinkWatchdog(0.25, 0.20);
    wd.recordPacket(1L, 0.0);
    ShadowPoseComparator cmp = new ShadowPoseComparator();
    Pose2d blueStart = new Pose2d(2.0, 4.1, new Rotation2d());
    cmp.compare("FrontCam", blueStart, blueStart);

    PreMatchSelfTest preMatch = new PreMatchSelfTest(hw, wd, cmp);
    Report bootReport =
        preMatch.evaluate(
            new Inputs(
                12.6,
                true,
                false,
                "rebuilt-2027-hash",
                "rebuilt-2027-hash",
                blueStart,
                blueStart,
                Map.of("FL", 0.2501, "FR", -0.1250),
                0.02));
    assertEquals(Severity.PASS, bootReport.overall());
    assertTrue(bootReport.isGoForMatch());

    // 160-second (8,000-tick at 50 Hz) full-match soak across Blue & Red alliances
    AllianceFlipper flipper = new AllianceFlipper(16.54, 8.21, FlipMode.ROTATIONAL_180);
    CoupledSwerveAccelLimiter limiter =
        new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());

    double dt = 0.02;
    Pose2d bluePose = blueStart;
    for (int tick = 0; tick < 8000; tick++) {
      double t = tick * dt;
      wd.recordPacket(tick + 2L, t);
      double vxCmd = Math.sin(0.25 * t) * 3.5;
      double vyCmd = Math.cos(0.20 * t) * 2.0;
      ChassisVelocities cmd = limiter.limit(new ChassisVelocities(vxCmd, vyCmd, 0.5), dt);
      assertTrue(Double.isFinite(cmd.vx) && Double.isFinite(cmd.vy));
      bluePose =
          new Pose2d(
              Math.clamp(bluePose.getX() + cmd.vx * dt, 0.5, 16.0),
              Math.clamp(bluePose.getY() + cmd.vy * dt, 0.5, 7.7),
              bluePose.getRotation().plus(Rotation2d.fromRadians(cmd.omega * dt)));
      Pose2d redPose = flipper.flip(bluePose);
      assertEquals(
          bluePose.getTranslation().getDistance(new Translation2d(8.27, 4.105)),
          redPose.getTranslation().getDistance(new Translation2d(8.27, 4.105)),
          1e-9);
    }
    assertEquals(LinkState.HEALTHY, wd.evaluate(160.0));

    // Verify full 7-feature demo repeatability at end of soak
    Elite2027FullStackDemo demo = new Elite2027FullStackDemo();
    EliteCycleSummary a = demo.runDemoCycle();
    EliteCycleSummary b = demo.runDemoCycle();
    assertEquals(a, b);
  }
}
