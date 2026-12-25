# Full-Stack 2027 Simulation Walkthrough

Follow these steps to run the integrated `YAPL` + `YACS` + `YAECE` simulation on your workstation and inspect every telemetry layer in AdvantageScope.

## Before you start

Install WPILib `2027.1-1.0-beta` (with Java 25) and AdvantageScope 2027, and make sure `YAECE`, `YACS`, and `YAPL` are published to your local Maven repository (`./gradlew publishToMavenLocal -x test` in each library repo).

## Run and inspect the full stack

{% stepper %}
{% step %}
### Run all JUnit 5 integration and 160-second soak tests

Execute the full Spotless and test gate from the repository root:

```sh
./gradlew spotlessCheck test
```

**Check it:** Confirm `FullStack2027IntegrationTest`, `Elite2027FullStackIntegrationTest`, `FullMatch160sSoakTest`, and `PitSelfTestAndJpdaIntegrationTest` all pass with zero warnings or Spotless violations.
{% endstep %}

{% step %}
### Launch the live 3D simulation server

Start `RebuiltSimRunner` so YACSim and YAECE stream 3D poses, planned paths, and RK4 projectile arcs over NetworkTables 4 (port `5810`):

```sh
./gradlew run
```

**Check it:** Confirm the console prints match ticks without uncaught exceptions or OBB collision warnings.
{% endstep %}

{% step %}
### Inspect telemetry in AdvantageScope 3D Field

Open AdvantageScope, connect to `127.0.0.1` (NT4), open a **3D Field** tab, and drag in:

- `/YACSim/SimTruthPose3d` (ground-truth 3D chassis pose)
- `/YACSim/ComponentPoses` (articulated turret, hood, intake, and animated swerve wheels)
- `yaece/telemetry/gamePieces` and `yaece/telemetry/recommendedTarget` (live tactical world model)
- `yaece/telemetry/plannedPath` (YAPL obstacle-avoiding route)

Set the tab's **Coordinate System** to **Center/Red**. All poses of this example use the field frame of WPILib 2027: the origin is at the center of the field, and X points at the blue wall.

Inside the program, the match still runs in the 2026 frame, with the origin in the blue corner. YACS measures from the center of the field by default, so its arena, wall and field file settings ask for `FieldOrigin.BLUE`. `BlueCornerFrame` converts what goes to YAECE and YAPS, and everything the program publishes.

**Check it:** Confirm the robot navigates cleanly around obstacles, stows its hood during gather/defense, and lands RK4 Fuel arcs cleanly into the Hub target.
{% endstep %}
{% endstepper %}

## If it did not work

- **Gradle cannot resolve `yaece`, `yacsim`, or `yapl`:** Run `./gradlew publishToMavenLocal -x test` in `YAECE`, `YACS/vendordep`, and `YAPL`, and check that versions in `gradle.properties` match each library's `gradle.properties`.
- **AdvantageScope shows no 3D robot model:** Verify AdvantageScope is connected to `127.0.0.1` on NT4 and that your custom asset folder points to the exported robot model.

## alpha8 Wave 1 & Wave 2 Integration (2026-11-29)

- **Wave 1 (`Alpha8Wave1Coordinator`):** Demonstrates offline `TbaEventCache` loading, `EmpiricalBayesTeamEstimator` shrinkage, `DisabledRobotDetector` fault detection, `DisabledRobotObstaclePromoter` NavGrid promotion, and `CadPhysicalSpecExtractor` single-source config sync.
- **Wave 2 (`Alpha8Wave2Coordinator`):** Demonstrates `yaece.strategy` OR/game-theory solvers (`NextSlotOptimizer`, `AmplifyWindowScheduler`, `EndgameStoppingSolver`, `WpaObjectiveArbiter`, `OnlineCapabilityTracker`, `PhantomCbbaCoordinator`, `BlottoDefenseAllocator`), `MatchDegradationSimModel`, and YAPL `AttcCbfSafetyFilter`.
- **Pit Sync & CI Drift Guard:** Stage offline event caches in the pits via `./gradlew yaecePitSync -PeventKey=2027mndu -PseasonYear=2027` in `YAECE`..
