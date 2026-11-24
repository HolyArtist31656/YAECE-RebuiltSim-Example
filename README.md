# YAECE-RebuiltSim-Example (WPILib 2027_alpha7 / Java 25)

A complete, runnable example FRC 2027 robot project consuming **YAECE `v2027.1.0-alpha1`** (`io.github.holyartist31656.yaece:yaece-commands3:2027.1.0-alpha1`) in a full 160-second **6-robot FRC 2026 REBUILT** simulation.

## What This Example Exercises

- **Bundled 2026 REBUILT Season Config**: Loads `/yaece/seasons/season_2026_rebuilt.json` directly from the YAECE JAR.
- **25-Second Active/Inactive HUB Shifts**: Drives `yaece.setDynamicKeyActive("hub_active", ...)` and `setDynamicKeyTimeRemaining(...)` across AUTO, Transition, Shifts 1–4, and Endgame.
- **6-Robot Field + 16 Floor FUEL**: Simulates ego swerve (`SimSwerveSubsystem`), 12-FUEL hopper/shooter (`SimFuelMechanism`), 2 moving allies, and 3 moving opponents (including an Endgame climber inside the Red TOWER G420 zone).
- **Commands v3 Coroutine + Instant Driver Override**: Wires `YamsSwerveHooks.create(...)` and `YaeceCommandFactory.runAutonomousEncounter(...)`.
- **AUTO_ADAPTIVE Defense & Score Ledger**: Reconciles self-scored FUEL with timestamped opponent observations.

## Run Locally on Windows 11 (Right Next to Your `YAECE` Clone)

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2027_alpha7\jdk"
$env:Path      = "$env:JAVA_HOME\bin;$env:Path"

# 1. Publish YAECE v2027.1.0-alpha1 to your local Maven cache (~/.m2)
Set-Location "C:\Users\nmoe1\Documents\GitHub\YAECE"
.\gradlew.bat publishToMavenLocal

# 2. Extract example project and reuse the Gradle 9.4.1 wrapper from YAECE
$zipPath    = "$env:USERPROFILE\Downloads\YAECE-RebuiltSim-Example-v2027.1.0-alpha1.zip"
$githubRoot = "C:\Users\nmoe1\Documents\GitHub"
$exDir      = Join-Path $githubRoot "YAECE-RebuiltSim-Example"

Expand-Archive -Path $zipPath -DestinationPath $githubRoot -Force
Copy-Item "C:\Users\nmoe1\Documents\GitHub\YAECE\gradlew"     $exDir -Force
Copy-Item "C:\Users\nmoe1\Documents\GitHub\YAECE\gradlew.bat" $exDir -Force
Copy-Item "C:\Users\nmoe1\Documents\GitHub\YAECE\gradle"      $exDir -Recurse -Force

# 3. Format, run all 4 end-to-end JUnit 5 tests, and run the 160-second match sim
Set-Location $exDir
.\gradlew.bat spotlessApply test run
```
