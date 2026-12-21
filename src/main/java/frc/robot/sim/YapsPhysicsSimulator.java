// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import java.util.Optional;
import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.adapters.wpilib.YapsNativeLoader;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.core.sensors.BodyFrameImuPreset;

/** Live 6-robot + 120-FUEL MuJoCo 4.1.0 YAPS arena bridge with AdvantageScope v27 Pose3d.struct telemetry. */
public final class YapsPhysicsSimulator implements AutoCloseable {
  public static final int ROBOT_COUNT = 6;
  public static final int FUEL_POOL_SIZE = 504;
  private final ArenaFieldSpec fieldSpec;
  private final YapsWorld world;
  private final YapsAdvantageScopeTelemetry telemetry;
  private YapsWorldSnapshot lastSnapshot;
  private double minBatteryVolts = 13.0;
  private double peakMotorTempCelsius = 22.0;
  private int flippedRobotTicks = 0;
  private int severeTiltTicks = 0;
  private double maxRobotFloorZMeters = 0.0;
  private double maxPerimeterFlexMm = 0.0;
  private boolean gatePrinted = false;

  public YapsPhysicsSimulator(final long seed) {
    this(seed, List.of());
  }

  public YapsPhysicsSimulator(final long seed, final List<YapsWorld.ArenaObstacle> obstacles) {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(60.0, 40.0)
            .withBrownoutVoltageVolts(6.8)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(seed)
            .build();
    this.fieldSpec = ArenaFieldSpec.rebuilt2026Default(RebuiltFieldSimulator.FIELD_LENGTH_M, 8.07);
    Optional<Path> lib = YapsNativeLoader.resolveLibraryPath();
    this.world =
        lib.map(
                p ->
                    YapsWorld.createArena(
                        cfg,
                        p,
                        ROBOT_COUNT,
                        FUEL_POOL_SIZE,
                        RebuiltFieldSimulator.FUEL_RADIUS_M,
                        0.27,
                        obstacles,
                        fieldSpec))
            .orElseGet(
                () ->
                    YapsWorld.createHeadlessArena(
                        cfg, ROBOT_COUNT, FUEL_POOL_SIZE, RebuiltFieldSimulator.FUEL_RADIUS_M));
    this.telemetry =
        YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
            .withBlueOriginCompact(7);
  }

  public void setHolonomicDriveTarget(double vx, double vy, double omega) {
    world.setHolonomicDriveTarget(vx, vy, omega);
  }

  public void setRobotHolonomicDriveTarget(int i, double vx, double vy, double om) {
    world.setRobotHolonomicDriveTarget(i, vx, vy, om);
  }

  public void setRobotPose(double x, double y, double yaw) {
    world.setRobotPose(x, y, yaw);
  }

  public void setRobotPose(int i, double x, double y, double yaw) {
    world.setRobotPose(i, x, y, 0.150, yaw, false);
  }

  public AdvantageScopePoseBridge.TelemetryPose robotPoseBlueOrigin(int i) {
    return world.robotPoseBlueOrigin(i);
  }

  public void setDriveVoltages(double fl, double fr, double bl, double br) {
    world.setDriveModuleVoltages(fl, fr, bl, br);
  }

  public void setGamePiecePose(int i, double x, double y, double z, boolean zv) {
    world.setGamePiecePose(i, x, y, z, zv);
  }

  public void launchGamePiece(
      int i, double x, double y, double z, double vx, double vy, double vz) {
    world.launchGamePiece(i, x, y, z, vx, vy, vz);
  }

  public void parkGamePiece(int i) {
    world.parkGamePiece(i);
  }

  public boolean isGamePieceActive(int i) {
    return world.isGamePieceActive(i);
  }

  public int pollFunnelCaptures(List<String> outAlliances) {
    return world.pollFunnelCaptures(fieldSpec.funnels(), outAlliances);
  }

  public int gamePieceCount() {
    return world.gamePieceCount();
  }

  public AdvantageScopePoseBridge.TelemetryPose gamePiecePoseBlueOrigin(int i) {
    return world.gamePiecePoseBlueOrigin(i);
  }

  public List<AdvantageScopePoseBridge.TelemetryPose> activeGamePiecePosesBlueOrigin() {
    return world.activeGamePiecePosesBlueOrigin();
  }

  public void launchFuel(
      double x, double y, double z, double vx, double vy, double vz, double spinY) {
    double safeZ = z;
    for (int r = 0; r < ROBOT_COUNT; r++) {
      AdvantageScopePoseBridge.TelemetryPose rp = world.robotPoseBlueOrigin(r);
      if (Math.hypot(x - rp.xMeters(), y - rp.yMeters()) < 0.55) {
        safeZ = Math.max(safeZ, rp.zMeters() + 0.17 + RebuiltFieldSimulator.FUEL_RADIUS_M);
      }
    }
    boolean launched = false;
    for (int k = 0; k < world.gamePieceCount(); k++) {
      if (!world.isGamePieceActive(k)) {
        world.launchGamePiece(k, x, y, safeZ, vx, vy, vz);
        launched = true;
        break;
      }
    }
    if (!launched) {
      world.launchProjectile(
          new ProjectileAerodynamicsModel.ProjectileFlightState(
              new AerodynamicVector(x, y, safeZ),
              new AerodynamicVector(vx, vy, vz),
              new AerodynamicVector(0.0, spinY, 0.0)));
    }
  }

  public YapsWorldSnapshot stepPeriod() {
    YapsWorldSnapshot snap = world.stepRobotPeriod();
    lastSnapshot = snap;
    minBatteryVolts = Math.min(minBatteryVolts, snap.batteryVoltageVolts());
    peakMotorTempCelsius = Math.max(peakMotorTempCelsius, snap.peakMotorWindingTempCelsius());
    maxPerimeterFlexMm = Math.max(maxPerimeterFlexMm, world.maxPerimeterFlexMeters() * 1000.0);
    for (int r = 0; r < ROBOT_COUNT; r++) {
      AdvantageScopePoseBridge.TelemetryPose rp = world.robotPoseBlueOrigin(r);
      double floorZ = rp.zMeters() - 0.150;
      if (floorZ > maxRobotFloorZMeters) {
        maxRobotFloorZMeters = floorZ;
      }
      double upZ = 1.0 - 2.0 * (rp.qx() * rp.qx() + rp.qy() * rp.qy());
      if (upZ < 0.0) {
        flippedRobotTicks++;
      }
      if (upZ < 0.50) {
        severeTiltTicks++;
      }
    }
    telemetry.publishArena(world, snap);
    if (!gatePrinted && snap.simulatedTimeSeconds() >= 159.99) {
      printGateSummary();
    }
    return snap;
  }

  private void printGateSummary() {
    gatePrinted = true;
    System.out.printf(
        Locale.ROOT,
        "[YAPS Physics Gate] Flips=%d | SevereTilts=%d | MaxRobotFloorZ=%.3fm | MaxPerimFlex=%.2fmm%n",
        flippedRobotTicks,
        severeTiltTicks,
        maxRobotFloorZMeters,
        maxPerimeterFlexMm);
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
    if (!gatePrinted) {
      printGateSummary();
    }
    telemetry.close();
    world.close();
  }
}
