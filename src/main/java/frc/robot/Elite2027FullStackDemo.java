// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yacsim.core.ballistics.AerodynamicCorrectionConfig;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel;
import yacsim.core.ballistics.ConstantRpmKickerTrimModel.LaunchOutput;
import yacsim.core.ballistics.ProjectileSpec;
import yacsim.core.ballistics.RobustShotSelector;
import yacsim.core.ballistics.RobustShotSelector.EvaluatedShot;
import yacsim.core.ballistics.RobustShotSelector.ShotCandidate;
import yaece.ballistics.EventBallisticTrim;
import yaece.bridges.CoprocessorLinkWatchdog;
import yaece.bridges.CoprocessorLinkWatchdog.LinkState;
import yaece.tactics.QuadraticPickupPlanner;
import yaece.tactics.QuadraticPickupPlanner.QuadraticTrajectory;
import yaece.world.HardwareStampedParams;
import yaece.world.ShadowPoseComparator;
import yaece.world.ShadowPoseComparator.HealthLevel;
import yapl.core.control.AutoHandoffGenerator;
import yapl.core.control.AutoHandoffGenerator.WaypointProfile;
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.nav.BoundedPathCache;

/**
 * End-to-end integration demo exercising all 7 alpha5 elite FRC 2027 upgrades across YAPL, YACS,
 * and YAECE.
 */
public final class Elite2027FullStackDemo {

  public record EliteCycleSummary(
      boolean bootOffsetsValid,
      HealthLevel shadowCameraHealth,
      boolean pickupAcceptedFresh,
      boolean pickupRejectedStale,
      LinkState watchdogDegradedState,
      LinkState watchdogTimeoutState,
      boolean pathCacheHitSameEpoch,
      boolean pathCacheClearedOnNewEpoch,
      double cornerMaxSpeedMps,
      double accelLimitedVxMps,
      double xLockVxMps,
      boolean robustShotFound,
      double trimmedExitSpeedMps,
      double trimmedTimeOfFlightSec) {}

  private final CoupledSwerveAccelLimiter accelLimiter =
      new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());
  private final BoundedPathCache pathCache = new BoundedPathCache(120, 0.8);
  private final ConstantRpmKickerTrimModel kickerTrimModel =
      new ConstantRpmKickerTrimModel(14.0, Math.toRadians(39.5), Math.toRadians(73.5));
  private final EventBallisticTrim eventTrim = new EventBallisticTrim();
  private final QuadraticPickupPlanner pickupPlanner = new QuadraticPickupPlanner();
  private final CoprocessorLinkWatchdog linkWatchdog = new CoprocessorLinkWatchdog(0.25, 0.20);
  private final HardwareStampedParams hardwareParams =
      new HardwareStampedParams("comp-2027", Map.of("FL", 0.250, "FR", -0.125), 0.001);
  private final ShadowPoseComparator shadowComparator = new ShadowPoseComparator();

  /** Runs one deterministic full-stack cycle covering all 7 alpha5 capabilities. */
  public EliteCycleSummary runDemoCycle() {
    // 1. Spectrum 3847 boot magnet-offset validation and shadow camera comparison (YAECE #6)
    boolean bootValid = hardwareParams.validate(Map.of("FL", 0.2503, "FR", -0.1252)).valid();
    Pose2d fusedPose = new Pose2d(2.0, 2.0, new Rotation2d());
    Pose2d shadowCamPose = new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(8.0));
    HealthLevel camHealth =
        shadowComparator.compare("FrontLeftCam", shadowCamPose, fusedPose).level();

    // 2. Mechanical Advantage 6328 quadratic pickup trajectory freshness gating (YAECE #1)
    QuadraticTrajectory pickupTraj =
        QuadraticPickupPlanner.fitThroughTarget(
            1L,
            new Translation2d(1.0, 1.0),
            new Translation2d(1.0, 0.0),
            new Translation2d(3.0, 2.0),
            1.0,
            5.0);
    boolean freshOk =
        pickupPlanner.offer(pickupTraj, new Translation2d(1.1, 1.0), new Translation2d(1.0, 0.0));
    boolean staleRejected =
        !pickupPlanner.offer(pickupTraj, new Translation2d(5.0, 5.0), new Translation2d(1.0, 0.0));

    // 3. Project Idun coprocessor link watchdog drop + timeout fail-safe (YAECE #2)
    linkWatchdog.recordPacket(1L, 1.00);
    linkWatchdog.recordPacket(4L, 1.04);
    LinkState degradedState = linkWatchdog.evaluate(1.08);
    LinkState timeoutState = linkWatchdog.evaluate(1.50);

    // 4. FRC 254 bounded path cache + BLine 2027 automatic corner handoff (YAPL #7)
    Translation2d pStart = new Translation2d(0.0, 0.0);
    Translation2d pMid = new Translation2d(2.0, 0.0);
    Translation2d pGoal = new Translation2d(2.0, 2.0);
    List<Translation2d> waypoints = List.of(pStart, pMid, pGoal);
    pathCache.put(pStart, pGoal, waypoints, 1L);
    boolean cacheHit =
        pathCache.lookup(new Translation2d(0.2, 0.1), new Translation2d(1.9, 2.0), 1L).isPresent();
    boolean epochCleared = pathCache.lookup(pStart, pGoal, 2L).isEmpty();
    List<WaypointProfile> profiles = AutoHandoffGenerator.generate(waypoints, 4.5, 6.0, 0.9);
    double cornerSpeed = profiles.get(1).maxCornerSpeedMps();

    // 5. Orbit 1690 coupled 3-axis accel limiter + X-lock defense planting (YAPL #3)
    accelLimiter.reset(0.0, 0.0);
    ChassisVelocities ramped = accelLimiter.limit(new ChassisVelocities(4.8, 0.0, 0.0), 0.02);
    accelLimiter.setXLockDefenseActive(true);
    ChassisVelocities locked = accelLimiter.limit(new ChassisVelocities(3.0, 1.0, 1.0), 0.02);

    // 6. Orbit 1690 / HighTide 4414 perturbation-robust shot selection (YACS #4)
    List<ShotCandidate> candidates =
        List.of(
            new ShotCandidate(11.0, Math.toRadians(45.0), 50.0),
            new ShotCandidate(12.5, Math.toRadians(60.0), 65.0),
            new ShotCandidate(14.0, Math.toRadians(70.0), 75.0));
    Optional<EvaluatedShot> bestShot =
        RobustShotSelector.selectMostRobust(
            ProjectileSpec.frcFuel2026(),
            AerodynamicCorrectionConfig.frcFuelHighFidelity(),
            0.65,
            2.0,
            4.0,
            0.25,
            Math.toRadians(1.0),
            candidates);

    // 7. OP Robotics 2056 constant-RPM kicker trim + per-event ballistic trim (YACS + YAECE #5)
    kickerTrimModel.setEventExitVelocityTrim(0.95);
    LaunchOutput launchOut = kickerTrimModel.compute(6.0, 55.0);
    eventTrim.setExitVelocityScale(0.95);
    double trimmedTof = eventTrim.applyToTimeOfFlight(0.80);

    return new EliteCycleSummary(
        bootValid,
        camHealth,
        freshOk,
        staleRejected,
        degradedState,
        timeoutState,
        cacheHit,
        epochCleared,
        cornerSpeed,
        ramped.vx,
        locked.vx,
        bestShot.isPresent(),
        launchOut.effectiveExitSpeedMps(),
        trimmedTof);
  }
}
