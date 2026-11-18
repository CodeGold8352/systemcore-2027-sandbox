# CLAUDE.md — FRC Team 8352 CODE Gold 2027 SystemCore sandbox

Practice port of our drivebase code to the **WPILib 2027 alpha** (SystemCore) for 313 Robotics / FRC Team 8352 CODE Gold.
Repo: https://github.com/CodeGold8352/systemcore-2027-sandbox — copied from https://github.com/CodeGold8352/SDS-Kraken-Base-Drive (the real 2026 robot code). Not synced back; alpha code can't run on our roboRIO.

## Stack (alpha — expect breaking changes, especially at WPILib Beta 1)
- WPILib 2027.0.0-alpha-8 (GradleRIO 2027.0.0-alpha-8, Java 25, Gradle 9.4.1). Install folder: `C:\Users\Public\wpilib\2027_alpha7` (the alpha-8 installer uses that name). Packages are `org.wpilib.*`.
- Commands v2 (`CommandsV2.json`, package `org.wpilib.command2`). Don't add Commands v3: it can't be mixed with v2, and CTRE swerve + PathPlannerLib use v2.
- CTRE Phoenix 6 26.70.0-alpha-2 swerve: SDS modules, Kraken X60 drive + steer, CANcoders, Pigeon 2 (ID 5)
- PathPlannerLib 2027.0.0-alpha-4.1
- LimelightLib 2 (2.0.0-beta9-alpha7) — replaces LimelightHelpers.java

## Layout
- `generated/TunerConstants.java` — Tuner X output, ported by hand to the 2027 API. Don't hand-edit module offsets/IDs; regenerate from Tuner X instead. `kCANBus = new CANBus()` (the default "" bus): `CANPort.CAN_S0` compiled but the simulated devices never answered on it.
- `subsystems/CommandSwerveDrivetrain.java` — drivetrain + `configureAutoBuilder()` (PathPlanner, ApplyRobotVelocity with wheel force feedforwards; path PID translation 10, rotation 7; flips paths on red). No vision timestamp conversion: Phoenix 6 and WPILib share a clock on SystemCore.
- `RobotContainer.java` — Xbox driver bindings, "Auto Mode" `Selectable` built by `AutoBuilder.buildAutoChooser("Square Test")` and published with `Tunables.publish`. Hold right bumper = `pathfindToPoseFlipped` to the Square Test start (2,3). SysId uses `view()`/`menu()` (were back/start).
- `SwerveTelemetry.java` — CTRE's 2027 telemetry (was `Telemetry.java`; renamed to avoid WPILib's new `Telemetry` class). Publishes under `Swerve/...`; field view is `Swerve/Pose`.
- `subsystems/Vision.java` — Limelight MegaTag2 via a `Limelight` object; camera pose (`kCamera*`) passed to its constructor; reads `readAcceptedPoseEstimates(MT2_WPIBLUE)` every loop. Values logged with `Telemetry.log`.
- `src/main/deploy/pathplanner/` — PathPlanner GUI files, unchanged from 2026.

## Autos
- `Square Test` (folder Tuning): 4 straight 2 m legs (2,3)->(4,3)->(4,5)->(2,5)->(2,3), heading held 0°, 1.5 m/s. Verified in 2027 sim on 2026-11-18: ends at (2.000, 2.999), 0°.

## Git workflow
- `main` is protected: PR + 1 mentor (code owner) approval, stale approvals dismissed, conversations must be resolved.
- Work on a branch per change, e.g. `port-limelight-fix`.

## Conventions for Claude
- Students learn from this code: explain changes, keep comments clear, prefer small focused diffs. Mark 2027-specific changes with a `2027:` comment.
- Build with `./gradlew build` using the 2027 JDK (`JAVA_HOME=C:\Users\Public\wpilib\2027_alpha7\jdk`). Simulate with `./gradlew run` (the 2026 `simulateJava` task was removed).
- Sim websocket protocol changed: set the mode with `">robotMode": 1` (1 = autonomous, 2 = teleop, 3 = utility), not `">autonomous"`.
- Don't change PID gains, current limits, or robot config values without saying why and what was measured.
