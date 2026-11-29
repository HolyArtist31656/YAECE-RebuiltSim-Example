// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: MIT

package frc.robot;

import java.util.List;
import java.util.Map;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yacsim.core.sensors.MatchDegradationSimModel;
import yaece.strategy.AmplifyWindowScheduler;
import yaece.strategy.BlottoDefenseAllocator;
import yaece.strategy.EndgameStoppingSolver;
import yaece.strategy.NextSlotOptimizer;
import yaece.strategy.OnlineCapabilityTracker;
import yaece.strategy.PhantomCbbaCoordinator;
import yaece.strategy.ScoringGridState;
import yaece.strategy.WpaObjectiveArbiter;
import yapl.core.safety.AttcCbfSafetyFilter;

/**
 * End-to-end Wave 2 (alpha8) integration coordinator exercising YACS degradation simulation, YAPL
 * aTTC-CBF reachability-tube filtering, and all YAECE Section 18 strategy and OR solvers.
 */
public final class Alpha8Wave2Coordinator {

  /** Immutable summary of the Wave 2 end-to-end verification run. */
  public record Wave2Summary(
      int chosenSlot,
      AmplifyWindowScheduler.Action amplifyAction,
      boolean climbNowAtEndgame,
      double leadRpWeight,
      double trackedDegradedCycleSec,
      String allyAssignedTask,
      int centerDefenders,
      double filteredClosingVx) {}

  private Alpha8Wave2Coordinator() {}

  /**
   * Executes the full Wave 2 cross-library pipeline deterministically.
   *
   * @return verification summary across YACS, YAPL, and YAECE
   */
  public static Wave2Summary runEndToEndVerification() {
    // 1. Slot tracking & next-slot marginal utility
    ScoringGridState grid =
        ScoringGridState.empty(12).markOccupied(0).markOccupied(1).markOccupied(2).markOccupied(3);
    WpaObjectiveArbiter.ObjectiveWeights leadWeights =
        WpaObjectiveArbiter.arbitrate(35.0, 25.0, true);
    NextSlotOptimizer.SlotSelection slot =
        NextSlotOptimizer.selectBestSlot(
                grid,
                List.of(
                    new NextSlotOptimizer.SlotCandidate(4, 3.0, 5.0, 0b11111L, 5, 6.0, 1.0, 0.0),
                    new NextSlotOptimizer.SlotCandidate(8, 5.0, 5.0, 0L, 0, 0.0, 0.0, 0.0)),
                leadWeights.rpPointWeight())
            .orElseThrow();

    // 2. Deb & Serfozo timed amplification scheduler
    AmplifyWindowScheduler amp = new AmplifyWindowScheduler(4, 20.0, 2.0, 5.0, 2.0);
    AmplifyWindowScheduler.Action ampAction = amp.recommend(4, 80.0, false, true);

    // 3. YACS cycle degradation -> YAECE RLS online tracker -> Endgame DP optimal stopping
    MatchDegradationSimModel simDeg = new MatchDegradationSimModel(5.0, 60.0, 1.5, 20.0);
    OnlineCapabilityTracker rls = new OnlineCapabilityTracker(5.0, 2.0, 20.0, 0.96, 1.0);
    for (int cycle = 0; cycle < 15; cycle++) {
      rls.update(simDeg.simulatedCycleTimeSeconds(65.0 + cycle * 4.0));
    }
    EndgameStoppingSolver.StoppingDecision stop =
        EndgameStoppingSolver.solve(9.5, rls.currentEstimate(), 5.0, 3.0, 5.0, 12.0, 0.9);

    // 4. Zero-radio Phantom CBBA & Colonel Blotto defense allocation
    Map<Integer, String> cbba =
        PhantomCbbaCoordinator.assignTasks(
            List.of(
                new PhantomCbbaCoordinator.AgentTaskBid(2181, "HUB_CYCLE", 9.5, true),
                new PhantomCbbaCoordinator.AgentTaskBid(254, "HUB_CYCLE", 8.5, true),
                new PhantomCbbaCoordinator.AgentTaskBid(254, "FEED_NEUTRAL", 8.0, true)));
    Map<String, Integer> blotto =
        BlottoDefenseAllocator.allocate(
            List.of(
                new BlottoDefenseAllocator.CorridorSpec("CENTER", 3.2, 0.85, 0.25),
                new BlottoDefenseAllocator.CorridorSpec("SOURCE", 2.0, 0.65, 0.25)),
            2);

    // 5. YAPL aTTC-CBF reachability-tube filtering against an approaching defender
    AttcCbfSafetyFilter attc = new AttcCbfSafetyFilter(1.2, 0.25, 4.5);
    AttcCbfSafetyFilter.AdversarialObstacle defender =
        new AttcCbfSafetyFilter.AdversarialObstacle(
            new Translation2d(2.0, 0.0), -2.0, 0.0, 0.85, 4.0, 0.10);
    ChassisVelocities safe =
        attc.filter(
            new Translation2d(0.0, 0.0), new ChassisVelocities(3.5, 0.4, 0.0), List.of(defender));

    return new Wave2Summary(
        slot.slotIndex(),
        ampAction,
        stop.departToClimbNow(),
        leadWeights.rpPointWeight(),
        rls.currentEstimate(),
        cbba.get(254),
        blotto.get("CENTER"),
        safe.vx);
  }
}
