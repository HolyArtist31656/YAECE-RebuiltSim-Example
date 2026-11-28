// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.sim;

import yaece.season.AllianceSide;
import yaece.season.MatchPeriod;

/**
 * Models the official FRC 2026 REBUILT 160-second match clock and Active/Inactive HUB shift
 * schedule (Section 6.4 of the 2026 Game Manual):
 *
 * <ul>
 *   <li>0–20 s: AUTO (both HUBs active)
 *   <li>20–30 s: Transition Shift (both HUBs active)
 *   <li>30–55 s: Shift 1 (Auto winner's HUB is INACTIVE; other alliance ACTIVE)
 *   <li>55–80 s: Shift 2 (alternates)
 *   <li>80–105 s: Shift 3 (alternates)
 *   <li>105–130 s: Shift 4 (alternates)
 *   <li>130–160 s: End Game (both HUBs active; G420 opponent TOWER protection active)
 * </ul>
 */
public final class RebuiltShiftSchedule {
  public static final double MATCH_DURATION_SEC = 160.0;

  public record ShiftState(
      String label,
      MatchPeriod period,
      boolean ourHubActive,
      double secondsRemainingInWindow,
      double matchTimeRemainingSec) {}

  private final AllianceSide ourAlliance;
  private final AllianceSide autoWinner;

  public RebuiltShiftSchedule(AllianceSide ourAlliance, AllianceSide autoWinner) {
    this.ourAlliance = ourAlliance;
    this.autoWinner = autoWinner;
  }

  public ShiftState evaluate(double elapsedSec) {
    double clamped = Math.max(0.0, Math.min(MATCH_DURATION_SEC, elapsedSec));
    double remaining = Math.max(0.0, MATCH_DURATION_SEC - clamped);

    if (clamped < 20.0) {
      return new ShiftState("AUTO", MatchPeriod.AUTO, true, 20.0 - clamped, remaining);
    }
    if (clamped < 30.0) {
      return new ShiftState("TRANSITION", MatchPeriod.TELEOP, true, 30.0 - clamped, remaining);
    }
    if (clamped >= 130.0) {
      return new ShiftState("ENDGAME", MatchPeriod.TELEOP, true, 160.0 - clamped, remaining);
    }

    int shiftIndex = (int) ((clamped - 30.0) / 25.0); // 0..3 -> Shifts 1..4
    double shiftEnd = 30.0 + (shiftIndex + 1) * 25.0;
    boolean autoWinnerActive = (shiftIndex % 2) == 1; // Inactive in Shifts 1 & 3, Active in 2 & 4
    boolean ourActive = (ourAlliance == autoWinner) ? autoWinnerActive : !autoWinnerActive;
    return new ShiftState(
        "SHIFT_" + (shiftIndex + 1), MatchPeriod.TELEOP, ourActive, shiftEnd - clamped, remaining);
  }
}
