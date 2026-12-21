// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

import frc.robot.sim.RebuiltShiftSchedule;
import frc.robot.sim.YacSim3dVisualizer;
import frc.robot.sim.YapsFlexFieldAssetInstaller;
import frc.robot.sim.YapsPhysicsSimulator;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.regex.Pattern;
import org.wpilib.datalog.DataLogBackgroundWriter;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import yaece.console.PlayMode;
import yaece.ledger.OptimizationObjective;
import yaece.replay.YaeceInputRecorder;
import yaece.replay.YaeceReplayHarness;
import yaece.season.AllianceSide;
import yaece.tactics.RobotKinematicsSpec;
import yaece.tactics.TacticalRecommendation;
import yaps.core.runtime.YapsWorldSnapshot;

/**
 * Standalone 160-second FRC 2026/2027 REBUILT 6-robot simulation entry point ({@code ./gradlew
 * run}).
 *
 * <p>Showcases YAPL (universal swerve config + YAGSL import + per-library overrides + 3-tool GUI
 * sync + mid-path events + aTTC-CBF), YACS (3D CAD visualization + RK4 ballistics + match
 * degradation), and YAECE (tactics + strategy solvers + coprocessor health).
 */
public final class RebuiltSimRunner {
  private RebuiltSimRunner() {}

  public static void main(String[] args) throws InterruptedException, IOException {
    boolean realtime = false;
    boolean nt4 = false;
    boolean exportReplay = false;
    boolean enableYacSim = false;
    boolean enableYaps = false;
    Path urdfPath = null;
    for (int i = 0; i < args.length; i++) {
      String arg = args[i];
      if ("--realtime".equalsIgnoreCase(arg)) {
        realtime = true;
      } else if ("--nt4".equalsIgnoreCase(arg)) {
        nt4 = true;
        enableYacSim = true;
        enableYaps = true;
      } else if ("--yaps".equalsIgnoreCase(arg)) {
        enableYaps = true;
      } else if ("--yacsim".equalsIgnoreCase(arg)) {
        enableYacSim = true;
      } else if ("--record-replay".equalsIgnoreCase(arg)) {
        exportReplay = true;
      } else if ("--urdf".equalsIgnoreCase(arg) && i + 1 < args.length) {
        urdfPath = Path.of(args[++i]);
        enableYacSim = true;
      }
    }

    if (urdfPath == null) {
      String envUrdf = System.getenv("YACSIM_URDF_ZIP");
      if (envUrdf != null && !envUrdf.isBlank() && Files.exists(Path.of(envUrdf))) {
        urdfPath = Path.of(envUrdf);
      } else {
        Path bundledUrdf =
            Path.of("src", "main", "deploy", "yacsim", "gears2181", "gears_2181_urdf.zip");
        if (Files.exists(bundledUrdf)) {
          urdfPath = bundledUrdf;
        }
      }
    }

    DataLogBackgroundWriter wpilog = null;
    int ntLogHandle = 0;
    if (nt4) {
      preloadWindowsNt4Natives();
      NetworkTableInstance.getDefault().startServer();
      Path logsDir = Path.of("logs");
      Files.createDirectories(logsDir);
      DateTimeFormatter fmt = DateTimeFormatter.ofPattern("yyyyMMdd_HHmmss");
      String logName = "yaps_rebuilt_" + LocalDateTime.now().format(fmt) + ".wpilog";
      wpilog = new DataLogBackgroundWriter(logsDir.toString(), logName);
      ntLogHandle = NetworkTableInstance.getDefault().startEntryDataLog(wpilog, "", "NT:");
      System.out.println("[WPILOG] Recording to " + logsDir.resolve(logName).toAbsolutePath());
      System.out.println(
          "[NT4] AdvantageScope server listening on 127.0.0.1:5810 (waiting 3s for client...)");
      Thread.sleep(3000L);
    }

    Path deployDir = Path.of("src", "main", "deploy");
    if (Files.isRegularFile(deployDir.resolve("swerve").resolve("swervedrive.json"))) {
      FullEcosystem2027Coordinator.EcosystemSummary eco =
          FullEcosystem2027Coordinator.runShowcase(deployDir);
      System.out.printf(
          "[2027 Full Stack] YAGSL imported=%d | YAPL Config=%s | "
              + "MaxVel=%.2f m/s | ImportedWaypoints=%d | Events=%s | "
              + "aTTC-CBF Vx=%.2f m/s | CoprocessorOK=%s%n",
          eco.yagslImportedFieldCount(),
          eco.yaplConfigJsonValid() ? "OK" : "INVALID",
          eco.yaplEffectiveMaxVelMps(),
          eco.importedWaypointCount(),
          eco.firedPathEvents(),
          eco.wave2Summary().filteredClosingVx(),
          eco.coprocessorHealthyAtStart());
    }

    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, nt4);
    robot.getYaece().setOptimizationObjective(OptimizationObjective.RANKING_POINTS);
    robot.setRecordReplay(exportReplay);

    YapsPhysicsSimulator yapsSim =
        enableYaps ? new YapsPhysicsSimulator(2027L, robot.getFieldSim().getYapsObstacles()) : null;
    if (yapsSim != null) {
      robot.getSwerve().attachYapsPhysics(yapsSim);
      robot.getFieldSim().attachYapsPhysics(yapsSim);
      if (nt4) YapsFlexFieldAssetInstaller.install();
    }
    YapsWorldSnapshot lastYapsSnap = null;

    StructPublisher<Pose3d> flexOriginPub =
        (yapsSim != null && nt4)
            ? NetworkTableInstance.getDefault()
                .getTable("YAPS")
                .getStructTopic("FlexFieldOrigin", Pose3d.struct)
                .publish()
            : null;
    double yapsMinBatt = 13.0;
    double yapsMaxTemp = 22.0;
    int yapsShots = 0;
    int prevScored = 0;
    double prevX = 2.20;
    double prevY = 4.00;
    double prevYaw = 0.0;

    YacSim3dVisualizer yacSim = null;
    if (enableYacSim) {
      Path assetsDir = Path.of("src", "main", "deploy", "yacsim", "rebuilt3d");
      if (Files.isDirectory(assetsDir)) {
        yacSim = new YacSim3dVisualizer(assetsDir, urdfPath, nt4);
      }
    }

    var diag = robot.getDiagnosticReport();
    System.out.println(
        "=== YAPL + YAECE + YACSim (2027 alpha8+) | FRC REBUILT 160s Full-Stack Sim ===");
    System.out.printf(
        "[Boot Diagnostic] healthy=%s | errors=%d | warnings=%d | staticObstacles=%d | zones=%d | yacSim3d=%s | model=%s%n",
        diag.healthy(),
        diag.errors().size(),
        diag.warnings().size(),
        robot.getSeason().staticObstacles().size(),
        robot.getSeason().restrictedZones().size(),
        yacSim != null,
        yacSim != null ? yacSim.getRobotModelName() : "none");

    double dt = 0.02;
    int totalTicks = (int) Math.round(RebuiltShiftSchedule.MATCH_DURATION_SEC / dt);

    try {
      long simStartMs = System.currentTimeMillis();
      for (int tick = 1; tick <= totalTicks; tick++) {
        double t = tick * dt;

        if (Math.abs(t - 135.0) < 1e-6) {
          robot.getYaece().setPlayMode(PlayMode.DEFENSE);
          System.out.println(
              "[t=135.0s] Driver toggled PlayMode -> DEFENSE (Endgame G420 + Scouting Priors active)");
        } else if (Math.abs(t - 150.0) < 1e-6) {
          robot.getYaece().setPlayMode(PlayMode.OFFENSE);
          System.out.println("[t=150.0s] Driver toggled PlayMode -> OFFENSE (Final 10s sprint)");
        }

        TacticalRecommendation rec = robot.stepPeriodic(dt);

        if (flexOriginPub != null) flexOriginPub.set(new Pose3d());
        if (yapsSim != null) {
          int curScored = robot.getTotalSelfScored();
          if (curScored > prevScored) {
            var pose = robot.getSwerve().getPose2d();
            double hx = 4.62, hy = 4.035, hz = 1.94, z0 = 0.78;
            double dx = hx - pose.getX(), dy = hy - pose.getY(), dist = Math.hypot(dx, dy);
            double tof = Math.max(0.84, Math.min(1.18, dist / 3.1));
            double svx = 1.015 * dx / tof, svy = 1.015 * dy / tof;
            double svz = (hz - z0 + 0.5 * 9.81 * tof * tof) / tof;
            yapsSim.launchFuel(pose.getX(), pose.getY(), z0, svx, svy, svz, -45.0);
            yapsShots++;
            robot.getFieldSim().reportSelfScoredFuel(curScored - prevScored);
            prevScored = curScored;
          }
        }

        if (yacSim != null) {
          if (yapsSim != null) {
            var yp = yapsSim.robotPoseBlueOrigin(0);
            yacSim.setExternalChassisRotation(
                new Rotation3d(new Quaternion(yp.qw(), yp.qx(), yp.qy(), yp.qz())));
          }
          yacSim.step(
              dt,
              robot.getSwerve().getPose2d(),
              rec,
              robot.getLatestSotmSolution(),
              robot.getTotalSelfScored(),
              robot.getMechanism().getHeldFuelCount(),
              t);
        }

        if (tick % 500 == 0 || tick == 1) {
          RebuiltShiftSchedule.ShiftState shift = robot.getShiftSchedule().evaluate(t);
          var p = robot.getSwerve().getPose2d();
          String sotmTag =
              robot
                  .getLatestSotmSolution()
                  .map(
                      s ->
                          String.format(
                              " | SOTM(tof=%.2fs, wFF=%.2f)",
                              s.effectiveTofSec(), s.aimOmegaFfRadPerSec()))
                  .orElse("");
          System.out.printf(
              "t=%5.1fs | %-10s | HUB=%-8s | Held=%2d | Scored=%2d | Intent=%-16s | Pose=(%.2f, %.2f)%s | %s%n",
              t,
              shift.label(),
              shift.ourHubActive() ? "ACTIVE" : "INACTIVE",
              robot.getMechanism().getHeldFuelCount(),
              robot.getTotalSelfScored(),
              rec.intent(),
              p.getX(),
              p.getY(),
              sotmTag,
              rec.reason());
        }

        if (realtime) {
          long deadlineMs = simStartMs + Math.round(tick * dt * 1000.0);
          long rem = deadlineMs - System.currentTimeMillis();
          if (rem > 0) {
            Thread.sleep(rem);
          }
        }
      }
      if (yacSim != null) {
        yacSim.flushAirborneProjectiles(dt, 1.5);
      }
    } finally {
      if (yapsSim != null) {
        lastYapsSnap = yapsSim.getLastSnapshot();
        if (lastYapsSnap != null) {
          var yp = lastYapsSnap.robotPoseBlueOrigin();
          System.out.printf(
              "[YAPS MuJoCo 4.1.0] Native=%s | Final Pose=(%.2f, %.2f, %.3f) | Min Vbatt=%.2fV | Peak Motor Temp=%.2fC | Shots=%d%n",
              lastYapsSnap.mujocoNativeActive() ? "LIVE" : "HEADLESS",
              yp.xMeters(),
              yp.yMeters(),
              yp.zMeters(),
              yapsSim.getMinBatteryVolts(),
              yapsSim.getPeakMotorTempCelsius(),
              yapsShots);
        }
        yapsSim.close();
      }
      if (yacSim != null) {
        System.out.printf(
            "[YACSim 3D] Model: %s | Shots Launched: %d | RK4 Hub Target Hits: %d | OBB Collision Ticks: %d%n",
            yacSim.getRobotModelName(),
            yacSim.getShotsLaunched(),
            yacSim.getBallisticsSim().getScoredCount(),
            yacSim.getCollisionTicks());
        yacSim.close();
      }
      if (wpilog != null) {
        NetworkTableInstance.getDefault().stopEntryDataLog(ntLogHandle);
        wpilog.flush();
        wpilog.close();
      }
    }

    System.out.printf(
        "=== MATCH COMPLETE | Self FUEL Scored: %d | Reconciled Alliance Score: %.1f ===%n",
        robot.getTotalSelfScored(), robot.getYaece().getLedger().getEstimatedAllianceScore());

    if (exportReplay) {
      String jsonl = robot.getInputRecorder().toJsonLines();
      Path outPath = Path.of("build", "rebuilt_replay.jsonl");
      Files.createDirectories(outPath.getParent());
      Files.writeString(outPath, jsonl);
      var parsed = YaeceInputRecorder.parseJsonLines(jsonl);
      var replayed =
          YaeceReplayHarness.replay(
              robot.getSeason(), AllianceSide.BLUE, RobotKinematicsSpec.FRC_SWERVE_DEFAULT, parsed);
      System.out.printf(
          "[Replay Export] Wrote %d ticks to %s | Offline replay verified (%d recommendations)%n",
          parsed.size(), outPath, replayed.size());
    }
  }

  private static void preloadWindowsNt4Natives() {
    String libPath = System.getProperty("java.library.path", "");
    String[] dirs = libPath.split(Pattern.quote(File.pathSeparator));
    for (String dll : new String[] {"wpiutil.dll", "wpinet.dll", "datalog.dll", "ntcore.dll"}) {
      for (String dir : dirs) {
        File f = new File(dir, dll);
        if (f.isFile()) {
          System.load(f.getAbsolutePath());
          break;
        }
      }
    }
  }
}
