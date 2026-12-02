// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.subsystems;

import org.wpilib.command3.Command;
import yaece.tactics.RobotInventoryState;

/**
 * Simulated 2026 REBUILT Darwin-class FUEL intake, high-capacity hopper, rapid-fire shooter, and
 * defensive stow mechanism.
 */
public final class SimFuelMechanism {
  /** Default Darwin-class high-capacity hopper size (40 FUEL). */
  public static final int DARWIN_HOPPER_CAPACITY = 40;

  /** Default Autonomous preloaded FUEL count (8 FUEL). */
  public static final int DARWIN_AUTO_PRELOAD = 8;

  private final int maxCapacity;
  private int heldFuelCount;
  private boolean stowed;
  private double scoreCooldownSec;

  public SimFuelMechanism(int maxCapacity, int initialFuelCount) {
    this.maxCapacity = maxCapacity;
    this.heldFuelCount = Math.min(maxCapacity, Math.max(0, initialFuelCount));
    this.stowed = false;
    this.scoreCooldownSec = 0.0;
  }

  public int getMaxCapacity() {
    return maxCapacity;
  }

  public int getHeldFuelCount() {
    return heldFuelCount;
  }

  public boolean isStowed() {
    return stowed;
  }

  public boolean canIntakeMore() {
    return !stowed && heldFuelCount < maxCapacity;
  }

  public boolean canScoreNow() {
    return !stowed && heldFuelCount > 0 && scoreCooldownSec <= 0.0;
  }

  public void tickCooldown(double dtSec) {
    if (scoreCooldownSec > 0.0) {
      scoreCooldownSec = Math.max(0.0, scoreCooldownSec - dtSec);
    }
  }

  public boolean tryIntakeOne() {
    if (!canIntakeMore()) {
      return false;
    }
    heldFuelCount++;
    return true;
  }

  public boolean tryShootOne() {
    if (!canScoreNow()) {
      return false;
    }
    heldFuelCount--;
    scoreCooldownSec = 0.165; // ~6 FUEL/sec Darwin-class burst fire rate
    return true;
  }

  public void deployForOffense() {
    this.stowed = false;
  }

  public void stow() {
    this.stowed = true;
  }

  public Command stowCommand() {
    return Command.noRequirements(co -> stow()).named("SimFuelMechanism.stow");
  }

  public RobotInventoryState toInventoryState() {
    return RobotInventoryState.holding("fuel", heldFuelCount);
  }
}
