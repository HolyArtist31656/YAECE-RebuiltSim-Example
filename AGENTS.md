# Agent Instructions (YAECE-RebuiltSim-Example)

Full-stack FRC 2027 simulation example (`HolyArtist31656/YAECE-RebuiltSim-Example`): Java 25, WPILib `2027.0.0-alpha-8`, LGPL-3.0-or-later, integrating `YAECE`, `YACS`, and `YAPL`.

## Source of truth

- Integration coordinators and tests live in `src/main/java/frc/robot/` and `src/test/java/frc/robot/`.
- CI (`.github/workflows/ci.yml`) clones `main` of `YAECE`, `YACS`, and `YAPL`, publishes them to `mavenLocal`, and runs `./gradlew spotlessCheck test`.

## Build and verify

```sh
./gradlew spotlessCheck test
```

- Spotless enforces Google Java Format (`1.28.0`, 100-character max line length).
- Keep `gradle.properties` dependency versions aligned with the `version` properties in `YAECE`, `YACS`, and `YAPL` so `mavenLocal` resolves cleanly in CI.

## Robot safety and simulation rules

- Never run `./gradlew deploy` unless explicitly asked by a human.
- Hard-stop values (CAN IDs, motor inversions, swerve offsets, current limits, soft limits, gear ratios) require explicit human confirmation before changing, with old value, new value, and failure mode stated in the PR.
- Compiling is not verification: every new cross-library feature must be exercised by a JUnit 5 integration or 160-second soak test.

## Git and PRs

- One feature per branch and PR; squash-merge into `main`.
