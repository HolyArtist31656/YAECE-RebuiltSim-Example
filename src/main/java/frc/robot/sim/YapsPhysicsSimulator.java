// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.nio.file.Path;
import java.util.Optional;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.sensors.BodyFrameImuPreset;

/** Live MuJoCo 4.1.0 YAPS physics bridge publishing NT4 telemetry for AdvantageScope. */
public final class YapsPhysicsSimulator implements AutoCloseable {
  private final YapsWorld world;
  private final NetworkTable table;
  private YapsWorldSnapshot lastSnapshot;
  private double minBatteryVolts = 13.0;
  private double peakMotorTempCelsius = 22.0;

  public YapsPhysicsSimulator(final long deterministicSeed) {
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(deterministicSeed)
            .build();
    Optional<Path> nativeLib = YapsNativeLoader.resolveLibraryPath();
    this.world =
        nativeLib
            .map(path -> YapsWorld.create(config, path))
            .orElseGet(() -> YapsWorld.createHeadless(config));
    this.table = NetworkTableInstance.getDefault().getTable("YAPS");
  }

  public void setHolonomicDriveTarget(final double vx, final double vy, final double omega) {
    world.setHolonomicDriveTarget(vx, vy, omega);
  }

  public void setDriveVoltages(
      final double flVolts, final double frVolts, final double blVolts, final double brVolts) {
    world.setDriveModuleVoltages(flVolts, frVolts, blVolts, brVolts);
  }

  public void launchFuel(
      final double x,
      final double y,
      final double z,
      final double vx,
      final double vy,
      final double vz,
      final double spinYRadPerSec) {
    world.launchProjectile(
        new ProjectileAerodynamicsModel.ProjectileFlightState(
            new AerodynamicVector(x, y, z),
            new AerodynamicVector(vx, vy, vz),
            new AerodynamicVector(0.0, spinYRadPerSec, 0.0)));
  }

  public YapsWorldSnapshot stepPeriod() {
    YapsWorldSnapshot snap = world.stepRobotPeriod();
    lastSnapshot = snap;
    minBatteryVolts = Math.min(minBatteryVolts, snap.batteryVoltageVolts());
    peakMotorTempCelsius = Math.max(peakMotorTempCelsius, snap.peakMotorWindingTempCelsius());
    table.getEntry("RobotPose").setDoubleArray(snap.advantageScopeCenterPoseArray());
    table.getEntry("BatteryVoltageVolts").setDouble(snap.batteryVoltageVolts());
    table.getEntry("SupplyCurrentAmps").setDouble(snap.totalSupplyCurrentAmps());
    table.getEntry("PeakMotorTempCelsius").setDouble(snap.peakMotorWindingTempCelsius());
    table.getEntry("ActiveContacts").setInteger(snap.activeContactCount());
    table.getEntry("MujocoNativeActive").setBoolean(snap.mujocoNativeActive());
    return snap;
  }

  public YapsWorldSnapshot getLastSnapshot() {
    return lastSnapshot;
  }

  public double getMinBatteryVolts() {
    return minBatteryVolts;
  }

  public double getPeakMotorTempCelsius() {
    return peakMotorTempCelsius;
  }

  @Override
  public void close() {
    world.close();
  }
}
