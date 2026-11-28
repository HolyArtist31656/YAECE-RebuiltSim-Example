// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot.subsystems;

import org.wpilib.command3.Command;
import yaece.tactics.RobotInventoryState;

/**
 * Simulated 2026 REBUILT FUEL intake, hopper (12-piece cap), shooter, and defensive stow mechanism.
 */
public final class SimFuelMechanism {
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
    scoreCooldownSec = 0.25; // 4 FUEL/sec burst fire rate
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
