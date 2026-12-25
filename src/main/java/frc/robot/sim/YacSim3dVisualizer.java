// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import yacsim.core.ballistics.FieldObstacle3d;
import yacsim.core.ballistics.ProjectilePhysicsSim;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.TrajectoryArcPublisher;
import yacsim.core.cad.CadAssetConfig;
import yacsim.core.drivetrain.CadDrivetrainConfig;
import yacsim.core.drivetrain.YamsDrivetrainBridge;
import yacsim.core.manifest.CadJointManifest;
import yacsim.core.manifest.CadLinkManifest;
import yacsim.core.manifest.CadRobotManifest;
import yacsim.core.manifest.CadUrdfOptions;
import yacsim.core.manifest.YacSimDiagnostic;
import yacsim.core.model.CadComponentConfig;
import yacsim.core.model.CadRobotConfig;
import yacsim.core.model.CadRobotSimulator;
import yacsim.core.physics.FieldOrigin;
import yacsim.core.yams.YamsMechanismBridge;
import yaece.tactics.EncounterIntent;
import yaece.tactics.ShootOnTheMoveSolver;
import yaece.tactics.TacticalRecommendation;

/**
 * Bridges YAECE's 160-second REBUILT tactical loop directly into YACSim {@code v2027.5.0-alpha1} 3D
 * CAD simulation: supports either FRC Team 2181 GEARS's native Onshape URDF ({@code
 * gears_2181_urdf.zip} with all 7 articulated mechanisms + 4 animated REV MAXSwerve modules) or the
 * lightweight built-in REBUILT 3D rig, paired with dual-pose {@code SimTruthPose3d} and a
 * 4-iteration RK4 Shoot-on-the-Move (SOTM) ballistic solver.
 */
public final class YacSim3dVisualizer implements AutoCloseable {
  private static final double DEFAULT_MODULE_HALF_TRACK = 0.30;
  private static final double DEFAULT_WHEEL_RADIUS = 0.0508;
  private static final double GEARS_2181_MODULE_HALF_TRACK = 0.3429; // 13.5 in REV MAXSwerve
  private static final double GEARS_2181_WHEEL_RADIUS = 0.0381; // 3 in REV MAXSwerve wheel

  private static final double MUZZLE_HEIGHT_METERS = 0.52;
  private static final double STOWED_HOOD_PITCH_RAD = Math.toRadians(-24.0);
  private static final double BACKSPIN_RAD_PER_SEC = 40.0;
  private static final double ARC_HOLD_AFTER_SHOT_SEC = 0.60;
  private static final double DEFAULT_HUB_X = 3.67;
  private static final double DEFAULT_HUB_Y = -0.065;
  private static final double DEFAULT_HUB_Z = 2.20;

  private final CadRobotSimulator cadSimulator;
  private final ProjectilePhysicsSim ballisticsSim;
  private final TrajectoryArcPublisher arcPublisher;
  private final Translation3d scoringTargetCenter;
  private final double[][] moduleXy;
  private final boolean usingGears2181Urdf;
  private final String robotModelName;

  private Pose2d prevPose = null;
  private volatile Pose2d currentPose = new Pose2d();
  private volatile Pose2d truthPose = new Pose2d();
  private volatile Rotation3d externalChassisRotation = null;
  private volatile double turretYawRad = 0.0;
  private volatile double hoodPitchRad = STOWED_HOOD_PITCH_RAD;
  private volatile double shooterAngleRad = 0.0;
  private volatile double spindexerAngleRad = 0.0;
  private volatile double topIntakeAngleRad = 0.0;
  private volatile double inputFeederAngleRad = 0.0;
  private volatile double climberHeightMeters = 0.0;

  private final double[] moduleDistances = new double[4];
  private final Rotation2d[] moduleAngles = {
    new Rotation2d(), new Rotation2d(), new Rotation2d(), new Rotation2d()
  };
  private volatile SwerveModulePosition[] modulePositions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };

  private int lastTotalSelfScored = 0;
  private int shotsLaunched = 0;
  private int collisionTicks = 0;
  private double arcHoldTimerSec = 0.0;

  public YacSim3dVisualizer(Path assetsDir, boolean enableNetworkTables) throws IOException {
    this(assetsDir, null, enableNetworkTables);
  }

  public YacSim3dVisualizer(Path assetsDir, Path urdfZipOrNull, boolean enableNetworkTables)
      throws IOException {
    List<FieldObstacle3d> obstacles =
        FieldObstacle3d.loadFieldManifest(assetsDir.resolve("yacsim-field.json"), FieldOrigin.BLUE)
            .stream()
            .map(YacSim3dVisualizer::toWpilib)
            .toList();
    this.scoringTargetCenter = findScoringTargetCenter(obstacles);
    this.ballisticsSim =
        new ProjectilePhysicsSim().withMaxActiveProjectiles(512).addObstacles(obstacles);
    this.arcPublisher = enableNetworkTables ? new TrajectoryArcPublisher("YACSim", false) : null;

    CadRobotConfig cfg;
    if (urdfZipOrNull != null && Files.exists(urdfZipOrNull)) {
      this.usingGears2181Urdf = true;
      double xy = GEARS_2181_MODULE_HALF_TRACK;
      this.moduleXy = new double[][] {{xy, xy}, {xy, -xy}, {-xy, xy}, {-xy, -xy}};
      cfg = buildGears2181UrdfConfig(assetsDir, urdfZipOrNull, enableNetworkTables);
    } else {
      this.usingGears2181Urdf = false;
      double xy = DEFAULT_MODULE_HALF_TRACK;
      this.moduleXy = new double[][] {{xy, xy}, {xy, -xy}, {-xy, xy}, {-xy, -xy}};
      cfg = buildLightweightRebuiltConfig(assetsDir, enableNetworkTables);
    }

    this.robotModelName = cfg.getRobotName();
    this.cadSimulator = new CadRobotSimulator(cfg, enableNetworkTables);
  }

  private CadRobotConfig buildGears2181UrdfConfig(
      Path assetsDir, Path urdfPath, boolean enableNetworkTables) throws IOException {
    System.out.println(
        "[YACSim 3D] Loading Team 2181 GEARS Onshape URDF with verified joint aliases + chassis baking: "
            + urdfPath);
    CadUrdfOptions urdfOptions =
        CadUrdfOptions.recommended()
            .excludeMeshPatterns("MAXSwerve")
            .withJointAlias("revolute_1", "Turret")
            .withJointAlias("revolute_8", "Hood")
            .withJointAlias("slider_1_1", "Climber")
            .withJointAlias("revolute_6", "Shooter")
            .withJointAlias("revolute_28", "Spindexer")
            .withJointAlias("revolute_26", "TopIntake")
            .withJointAlias("revolute_11", "Input")
            .keepOnlyJoints(
                List.of("Turret", "Hood", "Climber", "Shooter", "Spindexer", "TopIntake", "Input"))
            .bakeUnboundLinksIntoChassis(true);

    CadRobotConfig cfg =
        CadRobotConfig.fromUrdfOrZip(urdfPath, urdfOptions)
            .withDrivetrainPoseSupplier(() -> currentPose)
            .withSimTruthPose2dSupplier(() -> truthPose)
            .ignoreRestingOverlaps()
            .withAutoInstallToAdvantageScope(enableNetworkTables);

    // Bind all 7 Team 2181 URDF joints with automatic URDF ancestor chaining (Hood rides on Turret)
    bindRevoluteFromManifest(cfg, "Turret", () -> turretYawRad, true);
    bindRevoluteFromManifest(cfg, "Hood", () -> hoodPitchRad, true);
    bindPrismaticFromManifest(cfg, "Climber", () -> climberHeightMeters, true);
    bindRevoluteFromManifest(cfg, "Shooter", () -> shooterAngleRad, false);
    bindRevoluteFromManifest(cfg, "Spindexer", () -> spindexerAngleRad, false);
    bindRevoluteFromManifest(cfg, "TopIntake", () -> topIntakeAngleRad, false);
    bindRevoluteFromManifest(cfg, "Input", () -> inputFeederAngleRad, false);

    // Overlay 4 animated 3-inch REV MAXSwerve forks & spoked wheels onto the baked chassis
    Path gearsDir = assetsDir.getParent().resolve("gears2181");
    Path forkMesh =
        Files.isRegularFile(gearsDir.resolve("swerve_fork.glb"))
            ? gearsDir.resolve("swerve_fork.glb")
            : assetsDir.resolve("swerve_fork.glb");
    Path wheelMesh =
        Files.isRegularFile(gearsDir.resolve("swerve_wheel.glb"))
            ? gearsDir.resolve("swerve_wheel.glb")
            : assetsDir.resolve("swerve_wheel.glb");
    if (cfg.getChassisAsset().isPresent()
        && Files.isRegularFile(forkMesh)
        && Files.isRegularFile(wheelMesh)) {
      List<Translation3d> corners =
          List.of(
              new Translation3d(
                  GEARS_2181_MODULE_HALF_TRACK,
                  GEARS_2181_MODULE_HALF_TRACK,
                  GEARS_2181_WHEEL_RADIUS),
              new Translation3d(
                  GEARS_2181_MODULE_HALF_TRACK,
                  -GEARS_2181_MODULE_HALF_TRACK,
                  GEARS_2181_WHEEL_RADIUS),
              new Translation3d(
                  -GEARS_2181_MODULE_HALF_TRACK,
                  GEARS_2181_MODULE_HALF_TRACK,
                  GEARS_2181_WHEEL_RADIUS),
              new Translation3d(
                  -GEARS_2181_MODULE_HALF_TRACK,
                  -GEARS_2181_MODULE_HALF_TRACK,
                  GEARS_2181_WHEEL_RADIUS));
      CadDrivetrainConfig dt =
          YamsDrivetrainBridge.fromYamsSwerve(
              cfg.getChassisAsset().get(),
              new CadAssetConfig(forkMesh),
              new CadAssetConfig(wheelMesh),
              GEARS_2181_WHEEL_RADIUS,
              corners,
              () -> currentPose,
              () ->
                  externalChassisRotation != null
                      ? externalChassisRotation
                      : new Rotation3d(0.0, 0.0, currentPose.getRotation().getRadians()),
              () -> modulePositions);
      cfg.withDrivetrain(dt);
    }

    YacSimDiagnostic.printReport(cfg);
    return cfg;
  }

  private CadRobotConfig buildLightweightRebuiltConfig(
      Path assetsDir, boolean enableNetworkTables) {
    Supplier<Pose3d> turretSupplier =
        () -> new Pose3d(0.0, 0.0, 0.24, new Rotation3d(0.0, 0.0, turretYawRad));
    Supplier<Pose3d> hoodSupplier =
        YamsMechanismBridge.chainParentChild(
            turretSupplier,
            () -> new Pose3d(0.08, 0.0, 0.22, new Rotation3d(0.0, hoodPitchRad, 0.0)));

    List<Translation3d> corners =
        List.of(
            new Translation3d(
                DEFAULT_MODULE_HALF_TRACK, DEFAULT_MODULE_HALF_TRACK, DEFAULT_WHEEL_RADIUS),
            new Translation3d(
                DEFAULT_MODULE_HALF_TRACK, -DEFAULT_MODULE_HALF_TRACK, DEFAULT_WHEEL_RADIUS),
            new Translation3d(
                -DEFAULT_MODULE_HALF_TRACK, DEFAULT_MODULE_HALF_TRACK, DEFAULT_WHEEL_RADIUS),
            new Translation3d(
                -DEFAULT_MODULE_HALF_TRACK, -DEFAULT_MODULE_HALF_TRACK, DEFAULT_WHEEL_RADIUS));

    CadDrivetrainConfig dt =
        YamsDrivetrainBridge.fromYamsSwerve(
            new CadAssetConfig(assetsDir.resolve("chassis.glb")),
            new CadAssetConfig(assetsDir.resolve("swerve_fork.glb")),
            new CadAssetConfig(assetsDir.resolve("swerve_wheel.glb")),
            DEFAULT_WHEEL_RADIUS,
            corners,
            () -> currentPose,
            () ->
                externalChassisRotation != null
                    ? externalChassisRotation
                    : new Rotation3d(0.0, 0.0, currentPose.getRotation().getRadians()),
            () -> modulePositions);

    return new CadRobotConfig("YAECE_Rebuilt_3D")
        .withDrivetrain(dt)
        .withSimTruthPose2dSupplier(() -> truthPose)
        .ignoreRestingOverlaps()
        .withAutoInstallToAdvantageScope(enableNetworkTables)
        .addComponent(
            new CadComponentConfig("Turret", new CadAssetConfig(assetsDir.resolve("turret.glb")))
                .withParentComponent("Chassis")
                .withPoseSupplier(turretSupplier))
        .addComponent(
            new CadComponentConfig("Hood", new CadAssetConfig(assetsDir.resolve("hood.glb")))
                .withParentComponent("Turret")
                .withPoseSupplier(hoodSupplier));
  }

  /** Advances the 3D view. {@code robotPoseInSim} is in the {@link BlueCornerFrame}. */
  public void step(
      double dt,
      Pose2d robotPoseInSim,
      TacticalRecommendation rec,
      Optional<ShootOnTheMoveSolver.SotmSolution> sotm,
      int totalSelfScored) {
    step(dt, robotPoseInSim, rec, sotm, totalSelfScored, 0, 0.0);
  }

  /** Advances the 3D view. {@code robotPoseInSim} is in the {@link BlueCornerFrame}. */
  public void step(
      double dt,
      Pose2d robotPoseInSim,
      TacticalRecommendation rec,
      Optional<ShootOnTheMoveSolver.SotmSolution> sotm,
      int totalSelfScored,
      int heldFuelCount,
      double matchTimeSec) {
    Pose2d robotPose = BlueCornerFrame.toWpilib(robotPoseInSim);
    this.truthPose = robotPose;
    this.currentPose = robotPose;

    double vxField = 0.0;
    double vyField = 0.0;
    double omega = 0.0;
    if (prevPose != null && dt > 1e-6) {
      vxField = (robotPose.getX() - prevPose.getX()) / dt;
      vyField = (robotPose.getY() - prevPose.getY()) / dt;
      double dTheta =
          Math.atan2(
              Math.sin(robotPose.getRotation().getRadians() - prevPose.getRotation().getRadians()),
              Math.cos(robotPose.getRotation().getRadians() - prevPose.getRotation().getRadians()));
      omega = dTheta / dt;
    }
    prevPose = robotPose;

    double heading = robotPose.getRotation().getRadians();
    double cosH = Math.cos(heading);
    double sinH = Math.sin(heading);
    double vxRobot = vxField * cosH + vyField * sinH;
    double vyRobot = -vxField * sinH + vyField * cosH;

    SwerveModulePosition[] updated = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      double mvx = vxRobot - omega * moduleXy[i][1];
      double mvy = vyRobot + omega * moduleXy[i][0];
      double spd = Math.hypot(mvx, mvy);
      moduleDistances[i] += spd * dt;
      if (spd > 1e-4) {
        moduleAngles[i] = new Rotation2d(Math.atan2(mvy, mvx));
      }
      updated[i] = new SwerveModulePosition(moduleDistances[i], moduleAngles[i]);
    }
    this.modulePositions = updated;

    boolean firedThisTick = totalSelfScored > lastTotalSelfScored;
    boolean activelyScoring =
        firedThisTick
            || rec.intent() == EncounterIntent.SCORE
            || rec.intent() == EncounterIntent.HOLD_STAGE;

    Translation3d launchOrigin =
        new Translation3d(robotPose.getX(), robotPose.getY(), MUZZLE_HEIGHT_METERS);
    ProjectileSpec fuelSpec = ProjectileSpec.frcFuel2026();
    SolvedShot shot = solveRk4Shot(fuelSpec, launchOrigin, scoringTargetCenter, vxField, vyField);

    if (activelyScoring) {
      this.turretYawRad = shot.muzzleYawRad() - heading;
      this.hoodPitchRad = -shot.muzzlePitchRad();
    } else {
      Translation3d target = rec.targetPose3d().getTranslation();
      double fieldAimYaw =
          Math.atan2(target.getY() - robotPose.getY(), target.getX() - robotPose.getX());
      this.turretYawRad = fieldAimYaw - heading;
      this.hoodPitchRad = STOWED_HOOD_PITCH_RAD;
    }

    // Animate Team 2181 auxiliary mechanisms (Shooter flywheel, Spindexer, TopIntake, Input,
    // Climber) in sync with YAECE's tactical intent and match clock
    double shooterRadPerSec = activelyScoring ? 45.0 : 10.0;
    this.shooterAngleRad += shooterRadPerSec * dt;
    if (heldFuelCount > 0 || activelyScoring || rec.intent() == EncounterIntent.GATHER) {
      this.spindexerAngleRad += 18.0 * dt;
    }
    if (rec.intent() == EncounterIntent.GATHER) {
      this.topIntakeAngleRad += 28.0 * dt;
      this.inputFeederAngleRad += 22.0 * dt;
    } else if (firedThisTick || arcHoldTimerSec > 0.0) {
      this.inputFeederAngleRad += 32.0 * dt;
    }
    double targetClimb = matchTimeSec >= 152.0 ? 0.42 : 0.0;
    this.climberHeightMeters += (targetClimb - this.climberHeightMeters) * Math.min(1.0, dt * 3.0);

    if (firedThisTick) {
      int delta = totalSelfScored - lastTotalSelfScored;
      lastTotalSelfScored = totalSelfScored;
      for (int i = 0; i < delta; i++) {
        ballisticsSim.launch(fuelSpec, launchOrigin, shot.fieldVelocityMps(), shot.backspin());
        shotsLaunched++;
      }
      arcHoldTimerSec = ARC_HOLD_AFTER_SHOT_SEC;
    } else if (arcHoldTimerSec > 0.0) {
      arcHoldTimerSec = Math.max(0.0, arcHoldTimerSec - dt);
    }

    boolean showArc = rec.intent() == EncounterIntent.SCORE || arcHoldTimerSec > 0.0;
    List<Pose3d> predictedArc =
        showArc
            ? ballisticsSim.predictArc(
                fuelSpec, launchOrigin, shot.fieldVelocityMps(), shot.backspin(), 0.04, 40)
            : List.of();

    ballisticsSim.step(dt);
    cadSimulator.simIterate();
    if (cadSimulator.hasAnyCollision()) {
      collisionTicks++;
    }

    cadSimulator.updateTelemetry();
    if (arcPublisher != null) {
      arcPublisher.publishPredictedArc(predictedArc);
      arcPublisher.publishActiveProjectiles(ballisticsSim);
    }
  }

  /**
   * Advances remaining airborne projectiles until all settle or {@code maxSeconds} elapses, so
   * buzzer-beater shots launched near the end of a match complete their RK4 flight into the Hub.
   */
  public void flushAirborneProjectiles(double dt, double maxSeconds) {
    int maxTicks = Math.max(1, (int) Math.ceil(maxSeconds / dt));
    for (int i = 0; i < maxTicks; i++) {
      if (ballisticsSim.getActiveProjectilePoses().length == 0) {
        break;
      }
      ballisticsSim.step(dt);
      if (arcPublisher != null) {
        arcPublisher.publishActiveProjectiles(ballisticsSim);
      }
    }
  }

  private static void bindRevoluteFromManifest(
      CadRobotConfig config,
      String jointName,
      DoubleSupplier angleRadSupplier,
      boolean allowCollisionReenable) {
    Optional<CadRobotManifest> manifestOpt = config.getManifest();
    if (manifestOpt.isEmpty()) {
      return;
    }
    CadRobotManifest manifest = manifestOpt.get();
    CadJointManifest joint;
    try {
      joint = manifest.getJoint(jointName);
    } catch (IllegalArgumentException e) {
      return;
    }
    if (!config.hasComponent(joint.childLink())) {
      return;
    }
    Supplier<Pose3d> local =
        () -> {
          double rad = angleRadSupplier.getAsDouble() * (joint.inverted() ? -1.0 : 1.0);
          return new Pose3d(joint.originMeters(), joint.originRotation())
              .transformBy(new Transform3d(new Translation3d(), joint.axis().toRotation3d(rad)))
              .transformBy(joint.zeroOffset());
        };
    config.withComponentPoseSupplier(
        joint.childLink(),
        chainFromManifest(config, manifest, joint, local),
        allowCollisionReenable);
  }

  private static void bindPrismaticFromManifest(
      CadRobotConfig config,
      String jointName,
      DoubleSupplier distanceMetersSupplier,
      boolean allowCollisionReenable) {
    Optional<CadRobotManifest> manifestOpt = config.getManifest();
    if (manifestOpt.isEmpty()) {
      return;
    }
    CadRobotManifest manifest = manifestOpt.get();
    CadJointManifest joint;
    try {
      joint = manifest.getJoint(jointName);
    } catch (IllegalArgumentException e) {
      return;
    }
    if (!config.hasComponent(joint.childLink())) {
      return;
    }
    Supplier<Pose3d> local =
        () -> {
          double d = distanceMetersSupplier.getAsDouble() * (joint.inverted() ? -1.0 : 1.0);
          Translation3d delta =
              switch (joint.axis()) {
                case X -> new Translation3d(d, 0.0, 0.0);
                case Y -> new Translation3d(0.0, d, 0.0);
                case Z -> new Translation3d(0.0, 0.0, d);
              };
          return new Pose3d(joint.originMeters(), joint.originRotation())
              .transformBy(new Transform3d(delta, new Rotation3d()))
              .transformBy(joint.zeroOffset());
        };
    config.withComponentPoseSupplier(
        joint.childLink(),
        chainFromManifest(config, manifest, joint, local),
        allowCollisionReenable);
  }

  private static Supplier<Pose3d> chainFromManifest(
      CadRobotConfig config,
      CadRobotManifest manifest,
      CadJointManifest joint,
      Supplier<Pose3d> localJointPoseSupplier) {
    String chassisName = manifest.chassis().map(CadLinkManifest::name).orElse("Chassis");
    String parentLink = joint.parentLink();
    if (parentLink == null
        || parentLink.isBlank()
        || parentLink.equals(chassisName)
        || parentLink.equalsIgnoreCase("Chassis")) {
      return localJointPoseSupplier;
    }

    Map<String, CadJointManifest> parentJointByChild = new LinkedHashMap<>();
    for (CadJointManifest j : manifest.joints()) {
      parentJointByChild.putIfAbsent(j.childLink(), j);
    }

    List<CadJointManifest> intermediateJoints = new ArrayList<>();
    Set<String> visited = new LinkedHashSet<>();
    String cur = parentLink;
    String liveAncestorLink = null;
    while (cur != null
        && !cur.isBlank()
        && !cur.equals(chassisName)
        && !cur.equalsIgnoreCase("Chassis")
        && visited.add(cur)) {
      if (config.hasComponent(cur)) {
        liveAncestorLink = cur;
        break;
      }
      CadJointManifest ancestorJoint = parentJointByChild.get(cur);
      if (ancestorJoint == null) {
        break;
      }
      intermediateJoints.add(ancestorJoint);
      cur = ancestorJoint.parentLink();
    }

    Collections.reverse(intermediateJoints);
    Pose3d intermediatePose = new Pose3d();
    for (CadJointManifest j : intermediateJoints) {
      intermediatePose =
          intermediatePose.transformBy(new Transform3d(j.originMeters(), j.originRotation()));
      if (!j.zeroOffset().equals(new Transform3d())) {
        intermediatePose = intermediatePose.transformBy(j.zeroOffset());
      }
    }
    final Transform3d intermediateTransform =
        new Transform3d(intermediatePose.getTranslation(), intermediatePose.getRotation());
    final boolean hasIntermediate = !intermediateJoints.isEmpty();

    if (liveAncestorLink != null) {
      final String ancestorKey = liveAncestorLink;
      Supplier<Pose3d> dynamicAncestor =
          () -> {
            Pose3d base =
                config
                    .getComponentPoseSupplier(ancestorKey)
                    .map(Supplier::get)
                    .orElseGet(Pose3d::new);
            return hasIntermediate ? base.transformBy(intermediateTransform) : base;
          };
      return YamsMechanismBridge.chainParentChild(dynamicAncestor, localJointPoseSupplier);
    }

    if (hasIntermediate) {
      final Pose3d fixedPrefix = intermediatePose;
      return YamsMechanismBridge.chainParentChild(() -> fixedPrefix, localJointPoseSupplier);
    }
    return localJointPoseSupplier;
  }

  /** The obstacles are loaded in the {@link BlueCornerFrame}. All this class publishes is not. */
  private static FieldObstacle3d toWpilib(FieldObstacle3d obs) {
    return new FieldObstacle3d(
        obs.name(), obs.localBounds(), BlueCornerFrame.toWpilib(obs.pose()), obs.scoringTarget());
  }

  private static Translation3d findScoringTargetCenter(List<FieldObstacle3d> obstacles) {
    for (FieldObstacle3d obs : obstacles) {
      if (obs.scoringTarget()) {
        var b = obs.localBounds();
        Translation3d localCenter =
            new Translation3d(
                0.5 * (b.minX() + b.maxX()),
                0.5 * (b.minY() + b.maxY()),
                0.5 * (b.minZ() + b.maxZ()));
        return obs.pose().getTranslation().plus(localCenter.rotateBy(obs.pose().getRotation()));
      }
    }
    return new Translation3d(DEFAULT_HUB_X, DEFAULT_HUB_Y, DEFAULT_HUB_Z);
  }

  private static SolvedShot solveRk4Shot(
      ProjectileSpec spec,
      Translation3d origin,
      Translation3d target,
      double vxRobotField,
      double vyRobotField) {
    double ox = origin.getX();
    double oy = origin.getY();
    double oz = origin.getZ();
    double tx = target.getX();
    double ty = target.getY();
    double tz = target.getZ();

    double g = spec.gravityMps2();
    double zApex = Math.max(tz + 0.75, oz + 2.35);
    double vz0 = Math.sqrt(2.0 * g * (zApex - oz));
    double tUp = vz0 / g;
    double tDown = Math.sqrt(2.0 * (zApex - tz) / g);
    double tof = tUp + tDown;

    double vx = (tx - ox) / tof;
    double vy = (ty - oy) / tof;
    double vz = vz0;

    double aimYaw = Math.atan2(ty - oy, tx - ox);
    double wx = Math.sin(aimYaw) * BACKSPIN_RAD_PER_SEC;
    double wy = -Math.cos(aimYaw) * BACKSPIN_RAD_PER_SEC;
    double wz = 0.0;

    int steps = Math.max(10, (int) Math.round(tof / 0.02));
    double dt = tof / steps;

    for (int iter = 0; iter < 4; iter++) {
      double px = ox;
      double py = oy;
      double pz = oz;
      double cvx = vx;
      double cvy = vy;
      double cvz = vz;
      for (int s = 0; s < steps; s++) {
        double[] a1 = accel(spec, cvx, cvy, cvz, wx, wy, wz);
        double vx2 = cvx + 0.5 * dt * a1[0];
        double vy2 = cvy + 0.5 * dt * a1[1];
        double vz2 = cvz + 0.5 * dt * a1[2];

        double[] a2 = accel(spec, vx2, vy2, vz2, wx, wy, wz);
        double vx3 = cvx + 0.5 * dt * a2[0];
        double vy3 = cvy + 0.5 * dt * a2[1];
        double vz3 = cvz + 0.5 * dt * a2[2];

        double[] a3 = accel(spec, vx3, vy3, vz3, wx, wy, wz);
        double vx4 = cvx + dt * a3[0];
        double vy4 = cvy + dt * a3[1];
        double vz4 = cvz + dt * a3[2];

        double[] a4 = accel(spec, vx4, vy4, vz4, wx, wy, wz);

        px += (dt / 6.0) * (cvx + 2.0 * vx2 + 2.0 * vx3 + vx4);
        py += (dt / 6.0) * (cvy + 2.0 * vy2 + 2.0 * vy3 + vy4);
        pz += (dt / 6.0) * (cvz + 2.0 * vz2 + 2.0 * vz3 + vz4);

        cvx += (dt / 6.0) * (a1[0] + 2.0 * a2[0] + 2.0 * a3[0] + a4[0]);
        cvy += (dt / 6.0) * (a1[1] + 2.0 * a2[1] + 2.0 * a3[1] + a4[1]);
        cvz += (dt / 6.0) * (a1[2] + 2.0 * a2[2] + 2.0 * a3[2] + a4[2]);
      }
      vx += (tx - px) / tof;
      vy += (ty - py) / tof;
      vz += (tz - pz) / tof;
    }

    double muzzleVx = vx - vxRobotField;
    double muzzleVy = vy - vyRobotField;
    double muzzleYaw = Math.atan2(muzzleVy, muzzleVx);
    double muzzlePitch = Math.atan2(vz, Math.max(1e-3, Math.hypot(muzzleVx, muzzleVy)));

    return new SolvedShot(
        new Translation3d(vx, vy, vz), new Translation3d(wx, wy, wz), muzzleYaw, muzzlePitch);
  }

  private static double[] accel(
      ProjectileSpec spec, double vx, double vy, double vz, double wx, double wy, double wz) {
    double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
    double ax = 0.0;
    double ay = 0.0;
    double az = -spec.gravityMps2();
    if (speed > 1e-6 && spec.airDensityKgPerM3() > 0.0) {
      double area = spec.crossSectionAreaM2();
      double invMass = 1.0 / spec.massKg();
      if (spec.dragCoefficient() > 0.0) {
        double drag =
            -0.5 * spec.airDensityKgPerM3() * spec.dragCoefficient() * area * speed * invMass;
        ax += drag * vx;
        ay += drag * vy;
        az += drag * vz;
      }
      double spinMag = Math.sqrt(wx * wx + wy * wy + wz * wz);
      if (spec.magnusLiftCoefficient() > 0.0 && spinMag > 1e-6) {
        double cx = wy * vz - wz * vy;
        double cy = wz * vx - wx * vz;
        double cz = wx * vy - wy * vx;
        double magnus =
            0.5
                * spec.airDensityKgPerM3()
                * spec.magnusLiftCoefficient()
                * area
                * spec.radiusMeters()
                * invMass;
        ax += magnus * cx;
        ay += magnus * cy;
        az += magnus * cz;
      }
    }
    return new double[] {ax, ay, az};
  }

  private record SolvedShot(
      Translation3d fieldVelocityMps,
      Translation3d backspin,
      double muzzleYawRad,
      double muzzlePitchRad) {}

  /** Sets the tilt of the chassis, in the {@link BlueCornerFrame}. */
  public void setExternalChassisRotation(Rotation3d rotation3d) {
    this.externalChassisRotation = BlueCornerFrame.toWpilib(rotation3d);
  }

  public CadRobotSimulator getCadSimulator() {
    return cadSimulator;
  }

  public ProjectilePhysicsSim getBallisticsSim() {
    return ballisticsSim;
  }

  /** The point the shots aim at, in the field frame of WPILib. */
  public Translation3d getScoringTargetCenter() {
    return scoringTargetCenter;
  }

  public int getShotsLaunched() {
    return shotsLaunched;
  }

  public int getCollisionTicks() {
    return collisionTicks;
  }

  public boolean isUsingGears2181Urdf() {
    return usingGears2181Urdf;
  }

  public String getRobotModelName() {
    return robotModelName;
  }

  @Override
  public void close() {
    cadSimulator.close();
    if (arcPublisher != null) {
      arcPublisher.close();
    }
  }
}
