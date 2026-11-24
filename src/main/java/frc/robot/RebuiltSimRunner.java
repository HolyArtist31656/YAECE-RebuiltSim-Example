package frc.robot;

import frc.robot.sim.RebuiltShiftSchedule;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.regex.Pattern;
import org.wpilib.networktables.NetworkTableInstance;
import yaece.console.PlayMode;
import yaece.ledger.OptimizationObjective;
import yaece.replay.YaeceInputRecorder;
import yaece.replay.YaeceReplayHarness;
import yaece.season.AllianceSide;
import yaece.tactics.RobotKinematicsSpec;
import yaece.tactics.TacticalRecommendation;

/**
 * Standalone 160-second FRC 2026 REBUILT 6-robot simulation entry point ({@code .\gradlew.bat
 * run}).
 *
 * <p>Showcases YAECE Phases 1-8 with full 2026 REBUILT field obstacles (Hubs, Towers, Trench
 * Pillars, Bumps, and Trench overhead bars), A* obstacle avoidance, {@code HazardAutoTuck}, {@code
 * ShootOnTheMoveSolver}, {@code ScoutingPriorRegistry}, G420 Endgame TOWER clamping, live
 * AdvantageScope NT4 streaming ({@code --realtime --nt4}), and JSONL replay export.
 */
public final class RebuiltSimRunner {
  private RebuiltSimRunner() {}

  public static void main(String[] args) throws InterruptedException, IOException {
    boolean realtime = false;
    boolean nt4 = false;
    boolean exportReplay = false;
    for (String arg : args) {
      if ("--realtime".equalsIgnoreCase(arg)) {
        realtime = true;
      } else if ("--nt4".equalsIgnoreCase(arg)) {
        nt4 = true;
      } else if ("--record-replay".equalsIgnoreCase(arg)) {
        exportReplay = true;
      }
    }

    if (nt4) {
      preloadWindowsNt4Natives();
      NetworkTableInstance.getDefault().startServer();
      System.out.println(
          "[NT4] AdvantageScope server listening on 127.0.0.1:5810 (waiting 3s for client...)");
      Thread.sleep(3000L);
    }

    RebuiltRobotContainer robot =
        new RebuiltRobotContainer(AllianceSide.BLUE, AllianceSide.BLUE, nt4);
    robot.getYaece().setOptimizationObjective(OptimizationObjective.RANKING_POINTS);
    robot.setRecordReplay(exportReplay);

    var diag = robot.getDiagnosticReport();
    System.out.println(
        "=== YAECE v2027.4.0-alpha1 | FRC 2026 REBUILT 160s 6-Robot Sim (Full Field Obstacles) ===");
    System.out.printf(
        "[Boot Diagnostic] healthy=%s | errors=%d | warnings=%d | staticObstacles=%d | zones=%d%n",
        diag.healthy(),
        diag.errors().size(),
        diag.warnings().size(),
        robot.getSeason().staticObstacles().size(),
        robot.getSeason().restrictedZones().size());

    double dt = 0.02;
    int totalTicks = (int) Math.round(RebuiltShiftSchedule.MATCH_DURATION_SEC / dt);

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
        Thread.sleep(20L);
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
