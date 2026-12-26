// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.Locale;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.field.AllianceColor;
import yaps.core.field.FieldOrigin;
import yaps.core.runtime.SimGamePieces;
import yaps.core.runtime.SimGamePieces.ScoredGamePiece;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.fieldpack.rebuilt.RebuiltField;
import yaps.spi.SeasonFieldManifest.FieldObstacle;

/**
 * Live 6-robot + 504-FUEL MuJoCo 4.1.0 arena on the YAPS {@link SimWorld} API.
 *
 * <p>Robot 0 is ours. All poses are from the blue origin, and a robot pose has {@code z} 0 when its
 * wheels stand on the carpet. Without the YAPS native library, the world runs headless.
 */
public final class YapsPhysicsSimulator implements AutoCloseable {
  public static final int ROBOT_COUNT = 6;
  public static final int FUEL_POOL_SIZE = 504;

  /** Height above the carpet that a launched ball must clear when a robot stands below it. */
  private static final double ROBOT_CLEARANCE_HEIGHT_M = 0.32;

  private static final double ROBOT_CLEARANCE_RADIUS_M = 0.55;
  private static final double GATE_SUMMARY_TIME_SEC = 159.99;

  private final SimWorld world;
  private final SimGamePieces fuel;
  private double minBatteryVolts = 13.0;
  private double peakMotorTempCelsius = 22.0;
  private int flippedRobotTicks = 0;
  private int severeTiltTicks = 0;
  private double maxRobotFloorZMeters = 0.0;
  private double maxPerimeterFlexMm = 0.0;
  private int blueHubCaptures = 0;
  private int redHubCaptures = 0;
  private int outOfBoundsFuel = 0;
  private boolean gatePrinted = false;

  /** Creates an arena with the Towers of the YAPS field pack. */
  public YapsPhysicsSimulator(final long seed) {
    this(seed, RebuiltField.defaultObstacles());
  }

  /**
   * Creates an arena with the given Towers.
   *
   * <p>This passes {@link RebuiltField#createConfig()} instead of selecting the whole field pack,
   * because the pack adds its own Towers. They reach 0.31 m farther into the field than those of
   * the YAECE season file, so robots would hit a Tower that the NavGrid does not know about.
   */
  public YapsPhysicsSimulator(final long seed, final List<FieldObstacle> obstacles) {
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Kilograms.of(55.0))
            .withTrackWidth(Meters.of(0.58))
            .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
            .withDriveMotor(DCMotor.getKrakenX60Foc(1))
            .withStatorCurrentLimit(Amps.of(60.0))
            .withSupplyCurrentLimit(Amps.of(40.0))
            .withBrownoutVoltage(Volts.of(6.8))
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withSeed(seed);
    this.world =
        new SimWorld(
            new SimWorldConfig(robotConfig)
                .withField(RebuiltField.createConfig())
                .withObstacles(obstacles.toArray(FieldObstacle[]::new))
                .withRobotCount(ROBOT_COUNT)
                .withGamePieceCount(FUEL_POOL_SIZE)
                .withGamePieceRadius(Meters.of(RebuiltFieldSimulator.FUEL_RADIUS_M))
                .withGamePieceMass(RebuiltField.FUEL_MASS)
                .withFieldOrigin(FieldOrigin.CENTER_RED)
                .withTelemetry("YAPS", TelemetryVerbosity.HIGH)
                .withGamePiecePeriod(Milliseconds.of(140.0)));
    this.fuel = world.getGamePieces();
  }

  /** Drives one robot at a velocity along the axes of the field, until the next drive call. */
  public void setFieldRelativeChassisSpeeds(int robotIndex, ChassisVelocities speeds) {
    world
        .getRobot(robotIndex)
        .setFieldRelativeChassisSpeeds(new ChassisVelocities(-speeds.vx, -speeds.vy, speeds.omega));
  }

  /** Drives our robot with one voltage per module, with all four modules pointing forward. */
  public void setDriveVoltages(Voltage fl, Voltage fr, Voltage bl, Voltage br) {
    Rotation2d forward = new Rotation2d();
    world.getRobot(0).setModuleInputs(fl, fr, bl, br, forward, forward, forward, forward);
  }

  /** Moves our robot and keeps its velocity. YAPS cannot move the other robots. */
  public void setSimPose(Pose2d pose) {
    world.setSimPose(BlueCornerFrame.toWpilib(pose));
  }

  public Pose2d getSimPose(int robotIndex) {
    return BlueCornerFrame.fromWpilib(world.getRobot(robotIndex).getSimPose());
  }

  public Pose3d getSimPose3d(int robotIndex) {
    return BlueCornerFrame.fromWpilib(world.getRobot(robotIndex).getSimPose3d());
  }

  public int getFuelCount() {
    return fuel.getCount();
  }

  /** Returns the poses of all FUEL in play. */
  public List<Pose3d> getFuelPoses() {
    return fuel.getPoses(FieldOrigin.CENTER_RED).stream().map(BlueCornerFrame::fromWpilib).toList();
  }

  /** Puts one FUEL on the field, at rest. */
  public void placeFuel(int index, Translation3d position) {
    fuel.place(index, BlueCornerFrame.toWpilib(position));
  }

  /**
   * Launches the next parked FUEL.
   *
   * @return {@code false} if all FUEL is in play already
   */
  public boolean launchFuel(Translation3d position, Translation3d velocityMps) {
    return fuel.launch(
            BlueCornerFrame.toWpilib(position), BlueCornerFrame.velocityToWpilib(velocityMps))
        >= 0;
  }

  /**
   * Launches a FUEL from above any robot it would otherwise start inside of. If all FUEL is in play,
   * it launches a visual-only projectile with the given spin about the field Y axis.
   */
  public void launchShot(Translation3d position, Translation3d velocityMps, double spinY) {
    double safeZ = position.getZ();
    for (int r = 0; r < ROBOT_COUNT; r++) {
      Pose3d robot = getSimPose3d(r);
      if (Math.hypot(position.getX() - robot.getX(), position.getY() - robot.getY())
          < ROBOT_CLEARANCE_RADIUS_M) {
        safeZ =
            Math.max(
                safeZ,
                robot.getZ() + ROBOT_CLEARANCE_HEIGHT_M + RebuiltFieldSimulator.FUEL_RADIUS_M);
      }
    }
    if (!launchFuel(new Translation3d(position.getX(), position.getY(), safeZ), velocityMps)) {
      Translation3d start = BlueCornerFrame.toWpilib(position);
      Translation3d velocity = BlueCornerFrame.velocityToWpilib(velocityMps);
      world.launchProjectile(
          new ProjectileAerodynamicsModel.ProjectileFlightState(
              new AerodynamicVector(start.getX(), start.getY(), safeZ),
              new AerodynamicVector(velocity.getX(), velocity.getY(), velocity.getZ()),
              new AerodynamicVector(0.0, -spinY, 0.0)));
    }
  }

  /**
   * Takes FUEL off the field that a robot picks up.
   *
   * @return number of FUEL taken, at most {@code maxCount}
   */
  public int collectFuelNear(double x, double y, double maxZ, double maxDistance, int maxCount) {
    // getPoses() skips parked FUEL, so walk both in step to know the number of each pose.
    List<Pose3d> poses = getFuelPoses();
    int next = 0;
    int taken = 0;
    for (int i = 0; i < fuel.getCount() && taken < maxCount; i++) {
      if (!fuel.isActive(i)) {
        continue;
      }
      Pose3d pose = poses.get(next++);
      if (pose.getZ() <= maxZ && Math.hypot(pose.getX() - x, pose.getY() - y) <= maxDistance) {
        fuel.park(i);
        taken++;
      }
    }
    return taken;
  }

  /** Parks the FUEL that fell into a Hub or left the field, and counts it. Call every period. */
  public void pollFuel() {
    for (ScoredGamePiece piece : fuel.pollScored()) {
      if (piece.alliance() == AllianceColor.BLUE) {
        blueHubCaptures++;
      } else {
        redHubCaptures++;
      }
    }
    outOfBoundsFuel += fuel.pollOutOfBounds().size();
  }

  /** Advances the arena by one 20 ms robot period and publishes it under {@code YAPS/}. */
  public void stepPeriod() {
    world.simIterate();
    minBatteryVolts = Math.min(minBatteryVolts, getBatteryVoltage().in(Volts));
    peakMotorTempCelsius =
        Math.max(peakMotorTempCelsius, world.getSnapshot().peakMotorWindingTempCelsius());
    maxPerimeterFlexMm = Math.max(maxPerimeterFlexMm, world.getMaxPerimeterFlex().in(Millimeters));
    for (int r = 0; r < ROBOT_COUNT; r++) {
      Pose3d robot = getSimPose3d(r);
      maxRobotFloorZMeters = Math.max(maxRobotFloorZMeters, robot.getZ());
      Quaternion q = robot.getRotation().getQuaternion();
      double upZ = 1.0 - 2.0 * (q.getX() * q.getX() + q.getY() * q.getY());
      if (upZ < 0.0) {
        flippedRobotTicks++;
      }
      if (upZ < 0.50) {
        severeTiltTicks++;
      }
    }
    world.updateTelemetry();
    if (!gatePrinted && world.getSimulationTime().in(Seconds) >= GATE_SUMMARY_TIME_SEC) {
      printGateSummary();
    }
  }

  private void printGateSummary() {
    gatePrinted = true;
    System.out.printf(
        Locale.ROOT,
        "[YAPS Physics Gate] Flips=%d | SevereTilts=%d | MaxRobotFloorZ=%.3fm | MaxPerimFlex=%.2fmm"
            + " | HubCaptures=%d blue, %d red | OutOfBounds=%d%n",
        flippedRobotTicks,
        severeTiltTicks,
        maxRobotFloorZMeters,
        maxPerimeterFlexMm,
        blueHubCaptures,
        redHubCaptures,
        outOfBoundsFuel);
  }

  /** Returns whether MuJoCo is running, so that robots and FUEL can collide. */
  public boolean isNativePhysicsActive() {
    return world.isNativePhysicsActive();
  }

  public Voltage getBatteryVoltage() {
    return world.getBatteryVoltage();
  }

  public Voltage getMinBatteryVoltage() {
    return Volts.of(minBatteryVolts);
  }

  public Temperature getPeakMotorTemperature() {
    return Celsius.of(peakMotorTempCelsius);
  }

  /** Returns how many FUEL MuJoCo dropped into the Hub of an alliance. */
  public int getHubCaptures(AllianceColor alliance) {
    return alliance == AllianceColor.BLUE ? blueHubCaptures : redHubCaptures;
  }

  /** Returns how many FUEL left the field. */
  public int getOutOfBoundsFuel() {
    return outOfBoundsFuel;
  }

  @Override
  public void close() {
    if (!gatePrinted) {
      printGateSummary();
    }
    world.close();
  }
}
