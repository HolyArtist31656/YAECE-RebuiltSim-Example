# YAECE-RebuiltSim-Example (FRC 2027 Full-Stack Reference)

Complete runnable FRC 2027 simulation project demonstrating **YAECE** (`v2027.6.6-alpha7`), **YACS / YACSim** (`v2027.6.6-alpha7`), and **YAPL** (`v2027.0.0-alpha7`) working together on **WPILib `2027.0.0-alpha-8`** and **Java 25** (Commands v3, zero third-party runtime JARs, `LGPL-3.0-or-later`).

## What Is Included

| Class | Role in the 2027 Full Stack |
| :--- | :--- |
| `RebuiltSimRunner` | Headless/live AdvantageScope NT4 simulation entry point (port `5810`) running a full 160-second match with 3D URDF kinematics and RK4 Fuel launches. |
| `RebuiltRobotContainer` | Wires `SimSwerveSubsystem`, `SimFuelMechanism`, `RebuiltFieldSimulator`, `RebuiltShiftSchedule`, and `YacSim3dVisualizer`. |
| `FullStack2027Coordinator` | Closed-loop autonomous cycle connecting YAPL Theta* pathfinding, YACS dynamic weight transfer + tire slip + terrain bump validation, and YAECE FOV negative clearing + dynamic post-bump shot gating. |
| `Elite2027FullStackDemo` | Exercises all 7 `alpha5` elite FRC 2027 upgrades (`CoupledSwerveAccelLimiter`, `BoundedPathCache`, `AutoHandoffGenerator`, `RobustShotSelector`, `ConstantRpmKickerTrimModel`, `QuadraticPickupPlanner`, `CoprocessorLinkWatchdog`, `HardwareStampedParams`, `ShadowPoseComparator`, `EventBallisticTrim`). |

## Automated Integration & Soak Suites

| Test Suite | What It Verifies |
| :--- | :--- |
| `FullStack2027IntegrationTest` | End-to-end YAPL + YACS + YAECE autonomous cycle with FOV ghost-piece clearing and post-bump shot gating. |
| `Elite2027FullStackIntegrationTest` | All 7 `alpha5` elite FRC 2027 features running together deterministically. |
| `FullMatch160sSoakTest` | `PreMatchSelfTest` GO/NO-GO boot validation + 8,000-tick (160 s at 50 Hz) Blue/Red mirrored full-match soak. |
| `PitSelfTestAndJpdaIntegrationTest` | `PitActuationSelfTest` (polarity, travel, battery `R_int`) + `JpdaTrackAssociator` crossing-target weight splitting. |

## Quick Start

1. Publish local builds of `YAECE`, `YACS`, and `YAPL` to `mavenLocal` (or let GitHub Actions CI build them automatically via `.github/workflows/ci.yml`).
2. Run formatting checks and all integration/soak tests:

```sh
./gradlew spotlessCheck test
```

3. Launch the live AdvantageScope 3D simulation runner:

```sh
./gradlew run
```

See [docs/WALKTHROUGH.md](docs/WALKTHROUGH.md) for a step-by-step student walkthrough of inspecting the 3D field, planned paths, and RK4 Fuel arcs in AdvantageScope.
