// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yaece.bridges.CoprocessorHealthMonitor;
import yaece.bridges.CoprocessorLinkWatchdog;
import yapl.core.FieldCoordinateSystem;
import yapl.core.config.YaplUniversalConfig;
import yapl.core.events.YaplEventRegistry;
import yapl.core.events.YaplEventTracker;
import yapl.core.events.YaplPathEvent;
import yapl.core.trajectory.YaplPath;
import yapl.core.trajectory.YaplPathImporter;

/**
 * End-to-end 2027 ecosystem coordinator uniting standalone YAPL ({@link YaplUniversalConfig},
 * {@link YaplPathImporter}, {@link FieldCoordinateSystem}, {@link YaplPathEvent}), YACS match
 * degradation simulation, and YAECE strategy and coprocessor health.
 */
public final class FullEcosystem2027Coordinator {

  /** Immutable summary of the full-ecosystem verification and simulation showcase. */
  public record EcosystemSummary(
      int yagslImportedFieldCount,
      boolean configComplete,
      boolean yaplConfigJsonValid,
      double yaplEffectiveMaxVelMps,
      int importedWaypointCount,
      boolean centerRedRoundTripExact,
      List<String> firedPathEvents,
      boolean coprocessorHealthyAtStart,
      boolean coprocessorFlaggedStale,
      Alpha8Wave2Coordinator.Wave2Summary wave2Summary) {}

  private FullEcosystem2027Coordinator() {}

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
        .maxLinearVelocityMps(4.2)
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
        .build();
  }

  public static EcosystemSummary runShowcase(Path deployDir) throws IOException {
    YaplUniversalConfig.Builder importedBuilder =
        YaplUniversalConfig.builderFromYagsl(deployDir.resolve("swerve"));
    int importedCount = importedBuilder.inspectCompleteness().importedFields().size();

    YaplUniversalConfig config = buildUniversalConfig(deployDir);
    String json = config.toYaplConfigJson();
    boolean jsonValid =
        json.contains("bumperLengthMeters") && json.contains("maxLinearVelocityMps");

    String pathJson =
        """
        {
          "name": "AutoCycle",
          "waypoints": [
            {"x": 2.0, "y": 4.0, "headingDeg": 0},
            {"x": 6.0, "y": 4.0, "headingDeg": 90}
          ]
        }
        """;
    YaplPath imported = YaplPathImporter.importPathJson(pathJson, "fallback");

    Pose2d samplePose = new Pose2d(2.0, 4.0, Rotation2d.fromDegrees(30.0));
    Pose2d centerRed = FieldCoordinateSystem.blueWallToCenterRed(samplePose, 16.54, 8.21);
    Pose2d back = FieldCoordinateSystem.centerRedToBlueWall(centerRed, 16.54, 8.21);
    boolean roundTripExact = samplePose.getTranslation().getDistance(back.getTranslation()) < 1e-9;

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

    CoprocessorLinkWatchdog watchdog = new CoprocessorLinkWatchdog(0.25, 0.20);
    CoprocessorHealthMonitor health = new CoprocessorHealthMonitor(watchdog, 0.15, 0.02);
    boolean healthyAtStart = health.evaluateFrame(1L, 10.00, 10.01).frameAccepted();
    boolean flaggedStale =
        health.pollWithoutFrame(10.50).linkState() != CoprocessorLinkWatchdog.LinkState.HEALTHY;

    Alpha8Wave2Coordinator.Wave2Summary wave2 = Alpha8Wave2Coordinator.runEndToEndVerification();

    return new EcosystemSummary(
        importedCount,
        exportedNames.size() == 4,
        jsonValid,
        config.motionProfile().maxLinearVelocityMps(),
        imported.waypoints().size(),
        roundTripExact,
        List.copyOf(fired),
        healthyAtStart,
        flaggedStale,
        wave2);
  }
}
