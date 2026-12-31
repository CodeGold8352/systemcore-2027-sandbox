# SystemCore 2027 Sandbox — FRC Team 8352 CODE Gold

> **`starter-chassis-mk5i` branch:** driving code for the 2027 starter chassis: SDS MK5i modules with
> Kraken motors, and the gyro (IMU) built into SystemCore instead of a Pigeon. It started from `drive-only`,
> so there is no PathPlanner, auto or Limelight. Left stick drives (field-centric), right stick turns,
> hold A = X-lock, hold B = point wheels with the left stick, left bumper = reset "forward".
>
> The chassis has the **R2** gear ratio, Kraken X60s for drive and steering, and SystemCore mounted flat.
>
> **Before running it on the real chassis**, set the CAN IDs, CANcoder offsets and module positions in
> `TunerConstants.java` (search for `TODO(robot)`). They are still the 2026 robot's, and wrong offsets
> point the wheels in random directions.
>
> This branch uses the 2027 **beta** (WPILib 2027.1-1.1-beta, Phoenix 6 27.0.0-beta-1), not the alpha versions
> listed below. A real robot needs the matching SystemCore beta image, and firmware 27.0 or newer on every
> CTRE motor and CANcoder. Open it with the
> [2027 beta WPILib](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta), not alpha 8.
>
> Check it in simulation with `./gradlew test` (about 30 seconds). The autos and vision sections below
> apply to `main` only.

Our drivebase code, ported to the **2027 WPILib alpha** for the new **SystemCore** controller.
It's for learning the 2027 changes in **simulation** before the season. It is not robot code.

> ⚠️ **Alpha software.** This code does **not** run on our roboRIO. Expect things to break when
> WPILib Beta 1 comes out — it will need the vendor libraries updated again.
> The real robot code stays in [SDS-Kraken-Base-Drive](https://github.com/CodeGold8352/SDS-Kraken-Base-Drive) (2026).

**Status:** builds, and the **Square Test** auto runs correctly in simulation
(drives the 2 m square and ends at (2.000, 2.999) facing 0°).

| | Version |
|---|---|
| WPILib | 2027.0.0-alpha-8 (Java 25) |
| CTRE Phoenix 6 | 26.70.0-alpha-2 |
| PathPlannerLib | 2027.0.0-alpha-4.1 |
| Limelight | LimelightLib 2 (2.0.0-beta9-alpha7) |
| Commands | v2 (see below for why not v3) |

---

## Setup

1. **Install WPILib 2027 Alpha 8** next to your 2026 install (it doesn't touch 2026).
   Download the **Windows (x64)** `.iso` from the "Downloads" list in the
   [Alpha 8 release notes](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8)
   (it's in the notes, not under "Assets"). Open the `.iso`, run `WPILibInstaller.exe`, pick **Everything**,
   and choose **Download for this computer only** when it asks about VS Code.
   It installs to `C:\Users\Public\wpilib\2027_alpha7` — that folder name is normal for Alpha 8.
2. Clone this repo and open the folder in **2027 WPILib VS Code** (not the 2026 one).
3. Build: `./gradlew build`. The first build downloads a lot.

## Run it in simulation

1. **Ctrl+Shift+P → WPILib: Simulate Robot Code** (or `./gradlew run` in a terminal — the old
   `simulateJava` task is gone in 2027).
2. In the Sim GUI, pick **Square Test** under **Auto Mode**, set the robot to **Autonomous**, and enable it.
3. Open the field view at **Swerve → Pose** to watch it drive the square.

A few red CAN "stale" messages in the first seconds are normal while the simulated motors start up.
If they keep coming every loop, something is wrong.

---

## What changed from 2026 (and why)

Every 2027 change in the code has a `2027:` comment next to it. The big ones:

**1. Package names.** `edu.wpi.first...` became `org.wpilib...`, and some classes moved
(e.g. `wpilibj2.command` → `org.wpilib.command2`). WPILib's import tool does most of this automatically.

**2. "Speeds" are now "Velocities".** `ChassisSpeeds` → `ChassisVelocities`,
`SwerveModuleState` → `SwerveModuleVelocity`. CTRE followed: `ApplyRobotSpeeds` → `ApplyRobotVelocity`,
and the drivetrain state has `Velocity` / `ModuleVelocities` instead of `Speeds` / `ModuleStates`.

**3. SmartDashboard is gone.**
- Showing values: `SmartDashboard.putNumber(...)` → `Telemetry.log(...)` (see `Vision.java`).
- The auto picker: `SendableChooser` → `Selectable`, published with `Tunables.publish("Auto Mode", ...)`.
  PathPlanner's `buildAutoChooser()` already returns a `Selectable`.

**4. Constants are ALL_CAPS.** `Rotation2d.kZero` → `Rotation2d.ZERO`, `Direction.kForward` → `Direction.FORWARD`.

**5. Xbox buttons use their real names.** `back()` → `view()`, `start()` → `menu()`.

**6. Limelight.** `LimelightHelpers.java` is gone — it needed a JSON library WPILib no longer includes.
LimelightLib 2 gives us a `Limelight` object instead. `readAcceptedPoseEstimates()` hands back every new
good pose since the last loop, already filtered.

**7. CTRE swerve.**
- `Telemetry.java` → `SwerveTelemetry.java` (CTRE's 2027 version), so it doesn't clash with WPILib's new `Telemetry` class.
- `CANBus` no longer takes a log-file name. SystemCore has numbered CAN ports (`CAN_S0` …), but in alpha-8
  simulation the devices only answered on the default bus, so we use `new CANBus()` for now.
- Removed the vision-timestamp conversion (`Utils.fpgaToCurrentTime`): on SystemCore, Phoenix 6 and WPILib
  share the same clock.

**8. Robot modes.** "Test" mode is now **"Utility"** (`utilityInit()`, etc.).

## Why not Commands v3?

WPILib 2027 adds Commands v3, but **you can't mix v2 and v3**. CTRE's swerve drivetrain and PathPlannerLib
both use v2, so we stay on v2 until they support v3. To try v3, make a separate small project from WPILib's
v3 examples.

## Known gaps

- **Not tested on real hardware.** We don't have a SystemCore yet. The CAN bus setting will need to match
  how the robot is wired.
- **Tuner X** can't regenerate `TunerConstants.java` for 2027 yet. It was ported by hand; module offsets
  and IDs are unchanged from 2026.
- **Field coordinates** may change in 2027 (CTRE's changelog says WPILib plans to change the field origin).
  Re-check paths when that lands.
- **Vision** doesn't do anything in simulation (there's no simulated Limelight).

## Rules

Same as our other repos: work on a branch, open a pull request, and a mentor approves it before it merges.
