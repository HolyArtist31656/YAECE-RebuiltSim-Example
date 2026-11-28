# YAECE-RebuiltSim-Example (WPILib 2027.0.0-alpha-8 / Java 25)

Full-stack **FRC 2027** simulation and integration example combining:

* **[YAECE](https://github.com/HolyArtist31656/YAECE)** (`2027.6.6-alpha1`) — Tactical world model, occlusion-aware FOV clearing, 3v3 `MatchRoster` scouting, and dynamic `ShotReadinessGate`
* **[YACS](https://github.com/HolyArtist31656/YACS)** (`2027.6.6-alpha1`) — 3D CAD physics, dynamic weight transfer, tire slip curves, terrain bump heightmaps, and `PathTrajectoryValidator`
* **[YAPL](https://github.com/HolyArtist31656/YAPL)** (`2027.0.0-alpha1`) — Pure-FSM Theta* pathfinding, polyline following, polar close-in alignment, and CBF obstacle filtering

## Prerequisites

* **JDK 25** (Adoptium Temurin 25 or WPILib 2027 JDK)
* **WPILib `2027.0.0-alpha-8`**

## Running Tests & Simulation

If building against local checkouts of `YAECE`, `YACS`, and `YAPL`, publish them to your local Maven repository first:

```bash
# Run inside each sibling repository checkout if using local snapshots:
./gradlew publishToMavenLocal
```

Then verify formatting, run all integration tests, and launch the simulation:

```bash
./gradlew spotlessCheck test
./gradlew run
```

## Key Entrypoints

* `frc.robot.FullStack2027Coordinator` — Wires `YAPL` pathfinding/control, `YACS` chassis dynamics & trajectory validation, and `YAECE` world model & shot gating together.
* `frc.robot.FullStack2027IntegrationTest` — End-to-end JUnit 5 verification of path arrival, physics feasibility, FOV piece clearing, and post-bump shot readiness.
* `frc.robot.RebuiltSimRunner` — 6-robot FRC 2026 REBUILT field simulation harness.

## License

This repository is licensed under the **GNU Lesser General Public License v3.0 or later (`LGPL-3.0-or-later`)**, matching YAMS, YACS, YAECE, and YAPL. See [LICENSE.txt](LICENSE.txt) for details.
