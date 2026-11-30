// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicReference;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaece.bridges.CoprocessorHealthMonitor;
import yaece.bridges.CoprocessorLinkWatchdog;
import yapl.core.config.YaplConfigDriftChecker;
import yapl.core.config.YaplConfigOverride;
import yapl.core.config.YaplLibraryConfig;
import yapl.core.config.YaplUnifiedSetup;
import yapl.core.config.YaplUniversalConfig;
import yapl.core.events.YaplEventRegistry;
import yapl.core.events.YaplEventTracker;
import yapl.core.events.YaplPathEvent;

/**
 * End-to-end 2027 ecosystem coordinator uniting YAPL's single-source {@link YaplUniversalConfig}
 * (pulled from YAGSL {@code deploy/swerve/}), per-library {@link YaplConfigOverride} modifiers,
 * 3-tool GUI verification/auto-fix (PathPlanner, BLine, Choreo), mid-path {@link YaplPathEvent}
 * triggers, YACS match degradation simulation, and YAECE strategy and coprocessor health.
 */
public final class FullEcosystem2027Coordinator {

  /** Immutable summary of the full-ecosystem verification and simulation showcase. */
  public record EcosystemSummary(
      int yagslImportedFieldCount,
      boolean configComplete,
      boolean deployConfigsInSync,
      double pathPlannerEffectiveMaxVelMps,
      double blineEffectiveMaxVelMps,
      double choreoEffectiveMassKg,
      double yaplEffectiveMaxVelMps,
      List<String> firedPathEvents,
      boolean coprocessorHealthyAtStart,
      boolean coprocessorFlaggedStale,
      Alpha8Wave2Coordinator.Wave2Summary wave2Summary) {}

  private FullEcosystem2027Coordinator() {}

  /**
   * Builds Team 2181 GEARS's shared {@link YaplUniversalConfig} by importing hardware parameters
   * from {@code deployDir/swerve}, supplementing robot-level physics and PIDs, and attaching
   * per-library {@link YaplConfigOverride} modifiers.
   */
  public static YaplUniversalConfig buildUniversalConfig(Path deployDir) throws IOException {
    Objects.requireNonNull(deployDir, "deployDir must not be null");
    return YaplUniversalConfig.builderFromYagsl(deployDir.resolve("swerve"))
        .robotMassKg(58.0)
        .robotMoiKgM2(6.2)
        .maxDriveSpeedMps(4.8)
        .wheelCof(1.2)
        .motorMaxAngularVelocityRadPerSec(500.0)
        .motorMaxTorqueNm(7.09)
        .bumperSizeMeters(0.88, 0.88)
        .maxLinearVelocityMps(4.5)
        .maxLinearAccelerationMps2(10.0)
        .maxAngularVelocityDegPerSec(540.0)
        .maxAngularAccelerationDegPerSec2(720.0)
        .nominalVoltage(12.0)
        .endTranslationToleranceMeters(0.03)
        .endRotationToleranceDeg(2.0)
        .intermediateHandoffRadiusMeters(0.45)
        .translationPid(5.0, 0.0, 0.0)
        .rotationPid(4.0, 0.0, 0.05)
        .crossTrackPid(0.25, 0.0, 0.0)
        .withPathPlannerOverride(
            YaplConfigOverride.builder()
                .scaleMaxLinearVelocity(0.80)
                .maxLinearAccelerationMps2(3.5)
                .translationPid(6.0, 0.0, 0.1)
                .build())
        .withBLineOverride(
            YaplConfigOverride.builder()
                .maxLinearVelocityMps(3.8)
                .crossTrackPid(0.35, 0.0, 0.0)
                .build())
        .withChoreoOverride(YaplConfigOverride.builder().robotMassKg(59.0).build())
        .build();
  }

  /**
   * Runs the full YAPL + YACS + YAECE verification showcase against {@code deployDir} without
   * mutating files on disk.
   */
  public static EcosystemSummary runShowcase(Path deployDir) throws IOException {
    YaplUniversalConfig.Builder importedBuilder =
        YaplUniversalConfig.builderFromYagsl(deployDir.resolve("swerve"));
    int importedCount = importedBuilder.inspectCompleteness().importedFields().size();

    YaplUniversalConfig config = buildUniversalConfig(deployDir);
    YaplUnifiedSetup.SwerveBinding binding =
        new YaplUnifiedSetup.SwerveBinding(
            Pose2d::new, p -> {}, ChassisVelocities::new, v -> {}, () -> false);
    YaplUnifiedSetup setup = new YaplUnifiedSetup(binding, config);

    AtomicReference<YaplLibraryConfig> ppCfg = new AtomicReference<>();
    AtomicReference<YaplLibraryConfig> blineCfg = new AtomicReference<>();
    AtomicReference<YaplLibraryConfig> choreoCfg = new AtomicReference<>();
    AtomicReference<YaplLibraryConfig> yaplCfg = new AtomicReference<>();
    setup
        .configurePathPlanner((swerve, cfg) -> ppCfg.set(cfg))
        .configureBLine((swerve, cfg) -> blineCfg.set(cfg))
        .configureChoreo((swerve, cfg) -> choreoCfg.set(cfg))
        .configureYapl((swerve, cfg) -> yaplCfg.set(cfg));

    YaplConfigDriftChecker.DriftReport drift = setup.verifyDeployConfigs(deployDir);

    // Exercise YAPL unified mechanism event registry + all 4 YaplPathEvent trigger types
    YaplEventRegistry<Runnable> registry =
        new YaplEventRegistry<Runnable>()
            .register("deployIntake", () -> () -> {})
            .register("spinUpShooter", () -> () -> {})
            .register("aimTurret", () -> () -> {})
            .register("fireFuel", () -> () -> {});
    List<String> exportedNames = new ArrayList<>();
    registry.bindAllTo((name, cmd) -> exportedNames.add(name));

    YaplEventTracker tracker =
        new YaplEventTracker(
            List.of(
                YaplPathEvent.atProgress(0.25, "deployIntake"),
                YaplPathEvent.atTime(1.20, "spinUpShooter"),
                YaplPathEvent.atPose(new Pose2d(3.2, 4.0, new Rotation2d()), 0.5, "aimTurret"),
                YaplPathEvent.atRemainingDistance(0.40, "fireFuel")));
    List<String> fired = new ArrayList<>();
    for (int step = 0; step <= 100; step++) {
      double progress = step / 100.0;
      double remaining = 4.0 * (1.0 - progress);
      double elapsed = step * 0.02;
      Pose2d pose = new Pose2d(1.0 + 3.0 * progress, 4.0, new Rotation2d());
      tracker.update(
          progress,
          remaining,
          elapsed,
          pose,
          eventName -> {
            registry.create(eventName).ifPresent(Runnable::run);
            fired.add(eventName);
          });
    }

    // Exercise YAECE CoprocessorHealthMonitor (healthy stream -> stale frame)
    CoprocessorLinkWatchdog watchdog = new CoprocessorLinkWatchdog(0.25, 0.20);
    CoprocessorHealthMonitor health = new CoprocessorHealthMonitor(watchdog, 0.15, 0.02);
    boolean healthyAtStart = health.evaluateFrame(1L, 10.00, 10.02).frameAccepted();
    boolean flaggedStale = !health.evaluateFrame(2L, 10.00, 10.50).frameAccepted();

    // Exercise YACS MatchDegradationSimModel + YAPL AttcCbfSafetyFilter + all YAECE strategy
    Alpha8Wave2Coordinator.Wave2Summary wave2 = Alpha8Wave2Coordinator.runEndToEndVerification();

    return new EcosystemSummary(
        importedCount,
        exportedNames.size() == 4,
        drift.inSync(),
        ppCfg.get().motionProfile().maxLinearVelocityMps(),
        blineCfg.get().motionProfile().maxLinearVelocityMps(),
        choreoCfg.get().physicalSpec().robotMassKg(),
        yaplCfg.get().motionProfile().maxLinearVelocityMps(),
        List.copyOf(fired),
        healthyAtStart,
        flaggedStale,
        wave2);
  }
}
