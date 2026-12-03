// Copyright (c) 2026 Nathan Moe / FRC Team 2181 GEARS
// SPDX-License-Identifier: LGPL-3.0-or-later

package frc.robot;

/** Path planning and collision-avoidance backend used by a simulated Darwin robot. */
public enum PlannerBackend {
  /** YAPL BitSetThetaStarPathfinder + DynamicAvoidanceConfig + soft-yield AttcCbfSafetyFilter. */
  YAPL_THETA_STAR_CBF,
  /** PathPlanner LocalADStar pathfinder only (no YAPL pathfinder, no YAPL aTTC-CBF). */
  PATHPLANNER_LOCAL_ADSTAR
}
