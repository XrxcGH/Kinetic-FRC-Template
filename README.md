# FRC Robot Template (WPILib 2026)

Robot code lives in [`src/main/java/frc/robot/`](src/main/java/frc/robot).

A batteries-included, **state-based** Java robot template with **full AdvantageKit
deterministic replay**. It wires up the whole modern toolchain - swerve,
PathPlanner + Choreo autonomous (with on-the-fly pathfinding), Elastic dashboard,
AdvantageKit logging → AdvantageScope, Glass, physics simulation, and unit tests
- and ships **fill-in-the-blank example mechanisms** (elevator, arm, wrist,
turret, shooter, intake, indexer, end effector, climber, CANdle LEDs), a
switchable **Limelight / PhotonVision** backend, **shoot-on-the-move** aiming, a
**sensor catalog**, and a **swerve test suite**.

Everything is driven from **one `Constants.java`** and coordinated by **one
`Superstructure` state machine**, and every subsystem - including the swerve
drivetrain - sits behind an **IO hardware-abstraction layer** so a recorded match
can be replayed bit-for-bit. Every mechanism (and the swerve modules) has both a
**Kraken X60** and a **NEO** IO, switchable with **one constant**. The project
**builds, tests, and simulates out of the box** with placeholders.

> WPILib 2026 / GradleRIO 2026.2.1 · Phoenix 6 v26 · REVLib 2026 ·
> PathPlanner 2026 · AdvantageKit v26 · PhotonVision v2026.

**Never opened a robot project before?** Do [Start here](#start-here) in order.
It is about three hours from nothing to a robot driving in simulation, and about
an hour more to make a real robot drive straight.

---

## Table of contents
- [Start here](#start-here)
- [The first hour](#the-first-hour)
- [Placeholders and your team number](#placeholders-and-your-team-number)
- [What's included](#whats-included)
- [Architecture](#architecture)
  - [State machine (no commands)](#state-machine-no-commands)
  - [AdvantageKit IO layers + deterministic replay](#advantagekit-io-layers--deterministic-replay)
- [Project structure](#project-structure)
- [The single Constants file](#the-single-constants-file)
- [What to change when something is wrong](#what-to-change-when-something-is-wrong)
- [Live tuning](#live-tuning)
- [Example mechanisms](#example-mechanisms)
- [Sensor catalog](#sensor-catalog)
- [Shoot-on-the-move](#shoot-on-the-move)
- [Vision: Limelight or PhotonVision](#vision-limelight-or-photonvision)
- [Utilities](#utilities)
- [Controls](#controls)
- [Autonomous + the swerve test suite](#autonomous--the-swerve-test-suite)
- [Dashboard, logging & replay](#dashboard-logging--replay)
- [Simulation & tests](#simulation--tests)
- [Adding / removing a mechanism](#adding--removing-a-mechanism)
- [Dependencies](#dependencies)
- [Moving to 2027](#moving-to-2027)
- [First-setup checklist](#first-setup-checklist)
- [Credits](#credits)

---

## Start here

Seven steps, in order. The times are for one person doing this the first time,
and most of the long ones are waiting on a download.

| Step | What | How long |
|---|---|---|
| 1 | Install WPILib 2026 | 30 to 45 min |
| 2 | Get this code onto your computer | 5 min |
| 3 | Put your team number in | 2 min |
| 4 | Open it in WPILib VS Code | 5 min + indexing |
| 5 | Build it | 5 to 20 min |
| 6 | Drive it in simulation | 10 min |
| 7 | Deploy to the real robot | 15 min |

About three hours in total. You can stop after step 6 and still have a robot that
drives, logs, and runs an autonomous, without owning a robot yet.

### 1. Install WPILib 2026 (30 to 45 minutes, mostly download)

Download the WPILib 2026 installer for your operating system from
<https://github.com/wpilibsuite/allwpilib/releases> and run it. When it asks,
pick **Everything** and **Install for this User**.

The installer brings its own copy of VS Code and its own Java. That is on
purpose: this project builds with the Java that WPILib ships, because WPILib's
native libraries can crash a unit test on an older one.

**Nothing below works until this is done.** [`settings.gradle`](settings.gradle)
looks for the WPILib install by name, and [`gradle.properties`](gradle.properties)
points Gradle at its Java, so a fresh clone on a machine without WPILib fails at
step 5 with a message about a missing plugin or an invalid Java home.

**How to know it worked:** you have a **2026 WPILib VS Code** shortcut, and this
folder exists:

| Your computer | The folder |
|---|---|
| Windows | `C:\Users\Public\wpilib\2026` |
| macOS, Linux | `~/wpilib/2026` |

### 2. Get this code onto your computer (5 minutes)

On GitHub press **Use this template** (or **Fork**), then clone your copy. If you
have never used git, **Code > Download ZIP** and unzip works fine for now.

Rename the folder to something you will recognize, like `9143-2026-Robot`. The
folder name is cosmetic: nothing in the build reads it.

**How to know it worked:** the folder holds `build.gradle`, `gradlew`, and `src/`.

### 3. Put your team number in (2 minutes)

Two edits, in two files. Both are listed again, with what happens if you skip
them, under [Placeholders and your team number](#placeholders-and-your-team-number).

1. [`.wpilib/wpilib_preferences.json`](.wpilib/wpilib_preferences.json): change
   `"teamNumber": 0` to your team number. This is the **only** place the team
   number lives.
2. [`Robot.java`](src/main/java/frc/robot/Robot.java): change the
   `"0000-XXXX-Robot-Template"` project name near the top of the constructor. It
   is a label written into every log file, so a wrong one costs you nothing today
   and confuses you in March.

**How to know it worked:** this prints nothing but README lines.

```bash
grep -rn -I "0000-XXXX" --exclude-dir=build --exclude-dir=bin --exclude-dir=.git --exclude-dir=.gradle --exclude-dir=.claude .
```

### 4. Open it in WPILib VS Code (5 minutes, plus a one-time index)

Open the **2026 WPILib VS Code** shortcut, not a regular VS Code: only that one
has the WPILib tools. Then **File > Open Folder** and pick your robot folder.

The first open is slow. The Java extension reads every source file and every
library once, and until it finishes it reports errors that are not real.

**How to know it worked:** open
[`Constants.java`](src/main/java/frc/robot/Constants.java), hover over
`Translation2d`, and you get documentation instead of a red underline.

### 5. Build it (5 to 20 minutes the first time, and it needs internet)

In the VS Code terminal:

```bash
./gradlew build          # compile, then run all eleven test classes
```

On Windows PowerShell that is `.\gradlew build`.

The first build downloads the vendor libraries (Phoenix 6, REVLib, PathPlanner,
AdvantageKit, PhotonVision). After that, `./gradlew build --offline` works with no
connection at all.

**How to know it worked:** the last line is `BUILD SUCCESSFUL`, and
`build/reports/tests/test/index.html` lists eleven test classes, all passing.

**If it fails, it is almost always one of these three:**

| What the error says | What is wrong | What to do |
|---|---|---|
| `given for org.gradle.java.home is invalid` | [`gradle.properties`](gradle.properties) points Gradle at the Windows WPILib Java, and you are not on Windows or you installed elsewhere | Edit that one line to your own WPILib Java (`~/wpilib/2026/jdk` on macOS and Linux), or delete the line if `JAVA_HOME` is already that Java |
| `Plugin [id: 'edu.wpi.first.GradleRIO'] was not found` | WPILib 2026 is not installed, and there is no internet to download the plugin instead | Do step 1. The build also prints a warning naming the folder it looked in |
| `Could not resolve` photonlib or akit-autolog | first build on a machine with no internet | Connect once, build once |

### 6. Drive it in simulation (10 minutes)

```bash
./gradlew simulateJava   # WPILib Sim GUI, with physics
```

Two windows open: the Sim GUI and its driver station panel. To drive:

1. In the Sim GUI open **DS > Joysticks** and drag a controller, or one of the
   **Keyboard** entries if you do not have one, onto **Joystick[0]**.
2. Set **Robot State** to **Teleoperated**.
3. Push the left stick.

**How to know it worked:** `AdvantageKit/RealOutputs/Swerve/Pose` in the Sim
GUI's NetworkTables view changes while you drive, and the mechanisms move when
you press the operator buttons on Joystick[1].

Nothing in this step needs a real robot or real numbers, which is why it is the
step that proves the code is sound before the robot exists.

### 7. Deploy to the real robot (15 minutes)

Connect your laptop to the robot's radio, or a USB cable to the roboRIO, start
the FRC Driver Station, then:

```bash
./gradlew deploy         # build, send the code to the roboRIO, restart it
```

If the team number is still `0`, the deploy stops right away and says so, instead
of spending a minute looking for a roboRIO that does not exist.

**How to know it worked:** the Driver Station's **Robot Code** light turns green.

The code now runs, but it does not yet know how your robot is built. That is
[the first hour](#the-first-hour).

### The rest of the commands

```bash
./gradlew build          # compile + unit tests
./gradlew deploy         # deploy to the roboRIO
./gradlew simulateJava   # WPILib Sim GUI, with physics
./gradlew test           # unit tests only
./gradlew replayWatch    # watch for an AdvantageScope replay export and re-run it
```

---

## The first hour

The shortest path from "the code runs" to "the robot drives straight." Do these
six and skip everything else. Every value is in
[`Constants.java`](src/main/java/frc/robot/Constants.java) under
`SwerveConstants`.

| # | What | Which constants | How long |
|---|---|---|---|
| 1 | Pick your module motor | `MODULE_MOTOR` | 1 min |
| 2 | Enter the CAN IDs | `FRONT_LEFT` through `BACK_RIGHT`, `PIGEON_ID` | 15 min |
| 3 | Measure the frame | `TRACK_WIDTH_METERS`, `WHEEL_BASE_METERS`, `WHEEL_RADIUS_METERS` | 5 min |
| 4 | Enter the gear ratios | `DRIVE_GEAR_RATIO`, `TURN_GEAR_RATIO` | 5 min |
| 5 | Zero the steering | `encoderOffsetRotations` in each module | 15 min |
| 6 | Test drive | nothing to edit | 15 min |

**1. Pick your module motor.** `MODULE_MOTOR = ModuleMotor.KRAKEN` or
`ModuleMotor.NEO`. That one value swaps the drive and steer motors on all four
modules.

**2. Enter the CAN IDs.** Open CTRE Tuner X (Kraken) or the REV Hardware Client
(NEO), read the device IDs off the bus, and fill in `FRONT_LEFT`, `FRONT_RIGHT`,
`BACK_LEFT`, `BACK_RIGHT`, and `PIGEON_ID`. If you type the same ID twice,
`./gradlew test` fails and names the field that clashed, so run it before you
deploy.

**3. Measure the frame.** `TRACK_WIDTH_METERS` is left wheel to right wheel and
`WHEEL_BASE_METERS` is front wheel to back wheel, both center to center of the
wheels. `WHEEL_RADIUS_METERS` is the wheel you actually have: a new SDS wheel is
2 inches, a worn one is not. Your odometry is only as good as these three
numbers.

**4. Enter the gear ratios.** From your module's spec sheet, as motor rotations
per output rotation. The template ships SDS MK4i L3+ numbers, which are probably
not yours.

**5. Zero the steering.** Point all four wheels straight forward with the bevel
gears all facing the same way, read each CANcoder's absolute position, and enter
the **negated** reading as `encoderOffsetRotations`. Tuner X's swerve setup
reports a value that is already negated, so paste that one as is. Check your
work: a straight wheel must then read 0.

**6. Test drive.** Run `./gradlew test`, then `./gradlew deploy`, enable teleop,
and push the driver's left stick forward. `DRIVE_SPEED_SCALE` ships at `0.5`,
which is deliberately slow. You are looking for three things: forward is forward,
the wheels do not fight each other, and letting go stops the robot.

If it drives but not straight, or turns the wrong way, the **Swerve Tests** autos
exist to tell you which number is wrong. Each one isolates a different failure:
see [Autonomous + the swerve test suite](#autonomous--the-swerve-test-suite).

### What to skip until later

| Skip for now | Why it can wait | Come back when |
|---|---|---|
| The example mechanisms (elevator, arm, wrist, turret, shooter, intake, indexer, end effector, climber, LEDs) | They are built with placeholder CAN IDs. On a real robot they raise "disconnected" alerts on the dashboard for motors you do not have, which is expected and does not stop the drivetrain | You have a real mechanism, and can copy the example closest to it |
| Vision (`VisionConstants`) | Odometry runs on the wheels and gyro alone. Vision only corrects it | A camera is mounted and you can measure where it sits |
| Shoot-on-the-move (`AimingCalculator`, the `ShooterConstants` tables) | It needs a target position and lookup tables filled in from real test shots | You are shooting at something |
| PathPlanner autos and `pathplanner/settings.json` | An auto is planned against the robot described in `settings.json`, so it is wrong until the numbers above are right | The robot drives straight |
| SysId and gain tuning | Feedforward and PID gains mean nothing until the gear ratios and wheel radius are right | Step 6 above works |
| [Live tuning](#live-tuning) | It ships OFF, so the robot runs exactly the gains in the deployed code, and turning it on later needs no redeploy | You sit down to tune gains, and want to edit them from the dashboard |

Everything you eventually have to do is in the
[First-setup checklist](#first-setup-checklist) at the bottom of this file.

---

## Placeholders and your team number

The project ships as `0000-XXXX-Robot-Template`, where `0000` stands for a team
number and `XXXX` for a robot or season name. Those characters appear in **two
files**, plus the folder name:

| Where | It says now | Change it to | Does it break anything? |
|---|---|---|---|
| [`.wpilib/wpilib_preferences.json`](.wpilib/wpilib_preferences.json) | `"teamNumber": 0` | your team number | **Yes.** `./gradlew deploy` cannot find a roboRIO without it, and the build now stops with that message instead of a network timeout |
| [`Robot.java`](src/main/java/frc/robot/Robot.java), the `ProjectName` metadata | `"0000-XXXX-Robot-Template"` | your project name | No. It is a label stored in every log file |
| The folder itself | `0000-XXXX-Robot-Template` | e.g. `9143-2026-Robot` | No. Nothing in the build reads the folder name |

There is no second copy of the team number anywhere. `build.gradle` reads it from
`wpilib_preferences.json` (`project.frc.getTeamNumber()`), and the WPILib VS Code
extension writes to that same file when you use **Set Team Number** from the
command palette. To check you got them all:

```bash
grep -rn -I "0000-XXXX" --exclude-dir=build --exclude-dir=bin --exclude-dir=.git --exclude-dir=.gradle --exclude-dir=.claude .
grep -n teamNumber .wpilib/wpilib_preferences.json
```

Three other lines assume a **path or a year** rather than a team number. Each is
one line, and each has a comment in its own file explaining it:

| File | The assumption | When it bites you |
|---|---|---|
| [`gradle.properties`](gradle.properties) | Gradle runs on the Java at `C:/Users/Public/wpilib/2026/jdk` | On macOS, on Linux, or on a Windows install somewhere else. `./gradlew` fails with "invalid Java home". Point that line at your own WPILib Java, or delete it if `JAVA_HOME` already is that Java |
| [`settings.gradle`](settings.gradle) | WPILib 2026 is installed, so its offline copy of the libraries can be used | Offline, on a machine with no WPILib. The build prints a warning naming the folder it looked in |
| [`.wpilib/wpilib_preferences.json`](.wpilib/wpilib_preferences.json) | `"projectYear": "2026"` | Next season. It has to match `frcYear` in `settings.gradle` and the year in the `gradle.properties` path |

---

## What's included

| Area | What you get |
|---|---|
| **Drivetrain** | AdvantageKit-native swerve (GyroIO + ModuleIO), closed-loop velocity, alliance-aware field drive, X-lock, SysId, PathPlanner pathfinding - fully replayable |
| **Motors** | Every mechanism + the swerve modules have both a **Kraken X60** and a **NEO** IO; switch with one constant |
| **Architecture** | A `Superstructure` state machine drives every mechanism; controllers are polled, not bound to commands |
| **Replay** | Full AdvantageKit **deterministic replay** via an IO layer in EVERY subsystem, drivetrain included (REAL / SIM / REPLAY modes) |
| **Autonomous** | PathPlanner **and** Choreo in one chooser; named commands; on-the-fly `AutoAlign`; a **swerve test suite** |
| **Dashboard** | Elastic layout served from the robot; auto tab-switching; alerts |
| **Vision** | Limelight **or** PhotonVision pose fusion, chosen with one constant |
| **Shooting** | Shoot-on-the-move solver (turret + flywheel + launch angle from pose, velocity, acceleration, 3D target); refuses to fire a shot it cannot make |
| **Not breaking things** | Stator current limits on every motor, automatic intake jam clearing, and a boot seed that survives a code redeploy |
| **Sensors** | A documented reference catalog of every popular FRC sensor (none wired in by default) |
| **Simulation** | Physics sim for the drivetrain and every mechanism (runs inside each IO) |
| **Tests** | Whole-robot smoke + repeat-enable regression, Choreo-loads, elevator IO-sim, AKit autolog end-to-end, auto-preview resolution, aiming physics, swerve gain/setpoint units, PathPlanner settings sync, impossible-shot refusal |
| **Mechanisms** | Elevator, Arm, Wrist, Turret, Shooter, Intake, Indexer, End Effector, Climber, LEDs |

---

## Architecture

### State machine (no commands)

There are no button→command bindings. Instead:

- **Subsystems are plain actuator classes.** Each exposes setpoint setters, state
  getters, and a `periodic()`. They own motors only - no commands, no sensors.
- **The [`Superstructure`](src/main/java/frc/robot/Superstructure.java) is the
  brain.** The robot is always in one `SuperState` (IDLE, INTAKE, HOLD, AIM,
  SHOOT, SCORE_LOW/MID/HIGH, CLIMB_DEPLOY, CLIMB, EJECT, MANUAL, TEST); its
  `periodic()` applies SAFE DEFAULTS for every actuator first, then the current
  state overrides only what it names - so a state can never leave an actuator
  running at a previous state's command.
- **Control is polling-based** in [`RobotContainer`](src/main/java/frc/robot/RobotContainer.java):
  teleop reads the controllers to drive the chassis and pick the state.

**The only command-based pieces** are the external tools that require it -
PathPlanner (autos, pathfinding) and SysId. The `CommandScheduler` runs each loop
solely for those; it never runs a mechanism.

### AdvantageKit IO layers + deterministic replay

Every mechanism is split into a small **IO layer** so its logic can be re-run
against a recorded log and reproduce the exact same behavior:

```
subsystems/arm/
  ArmIO.java          # interface + @AutoLog ArmIOInputs (everything read FROM hardware)
  ArmIOTalonFX.java   # Kraken X60: talks to the TalonFX; advances the physics sim
  ArmIONeo.java       # NEO: same behavior on a Spark MAX (chosen by ArmConstants.MOTOR_TYPE)
  Arm.java            # subsystem: reads inputs, acts ONLY on them, applies setpoints
```

- `@AutoLog` generates `ArmIOInputsAutoLogged`, which serializes the inputs to the
  log and (in replay) reads them back.
- The subsystem's `periodic()` calls `io.updateInputs(inputs)` →
  `Logger.processInputs(...)`, then makes all decisions from `inputs` - never from
  hardware directly. That is what makes replay deterministic.

**Kraken ↔ NEO:** each mechanism has a `MOTOR_TYPE` constant in its
`Constants` section (and the swerve modules have `SwerveConstants.MODULE_MOTOR`).
Set it to `KRAKEN` or `NEO` and RobotContainer builds the matching IO
(`XxxIOTalonFX` or `XxxIONeo`) - no other change. The swerve gains are defined
once in volts/wheel units and each IO converts them to its controller's native
units, so one set of constants serves both; still re-verify with SysId after
switching. Both vendor IOs carry their own physics sim (`TalonFXSimState` /
REV `SparkSim`), so SIM honors `MOTOR_TYPE` and the NEO path is exercised by
`simulateJava` instead of shipping untested.

**Modes** ([`Constants.LoggingConstants.getMode()`](src/main/java/frc/robot/Constants.java)):

| Mode | When | IO used | Behavior |
|---|---|---|---|
| REAL | on the roboRIO | `XxxIOTalonFX` / `XxxIONeo` (per `MOTOR_TYPE`) | log inputs+outputs to disk + NT |
| SIM | on a laptop (`simulateJava`) | hardware IO per `MOTOR_TYPE` (both vendors simulate) / `ModuleIOSim` | log to NT |
| REPLAY | re-run a log | no-op `XxxIO(){}` | inputs come from the log; time driven by the log |

Set `LoggingConstants.SIM_MODE = Mode.REPLAY`, then `./gradlew replayWatch` (or open
a `.wpilog` in AdvantageScope) to step through a match frame-by-frame.

**The drivetrain is AKit-native** (a hand-rolled `GyroIO` + four `ModuleIO`s with
a WPILib `SwerveDrivePoseEstimator`), so it replays deterministically like every
mechanism - no CTRE `SwerveDrivetrain` black box. Odometry runs on a
high-frequency signal thread (`PhoenixOdometryThread`, at
`ODOMETRY_FREQUENCY_HZ` - 100 Hz default, polled on the rio bus; on a CANivore
CAN FD bus it timesync-blocks instead, and you can raise the constant to 250 Hz)
for Kraken modules + the Pigeon, feeding every sample into the pose estimator;
NEO/sim fall back to one sample per 50 Hz loop automatically.

---

## Project structure

```
src/main/java/frc/robot/
├── Main.java · Robot.java · RobotContainer.java
├── Superstructure.java     # the state machine that drives every mechanism
├── RobotState.java         # global pose/velocity snapshot (optional convenience)
├── Constants.java          # THE single constants file (swerve merged in; Mode enum)
├── Sensors.java            # sensor catalog + integration guide (reference only)
├── Dashboard.java · LimelightHelpers.java
├── util/
│   ├── AimingCalculator.java  # shoot-on-the-move solver
│   ├── AllianceFlipUtil.java  # flip BLUE field positions to RED
│   ├── AutoAlign.java         # generic pathfind-to-pose
│   ├── GeomUtil.java · EqualsUtil.java
│   ├── DriveToPose.java       # terminal drive-to-pose P controller (AutoAlign's last step)
│   ├── LocalADStarAK.java     # AKit-compatible pathfinder
│   ├── SparkUtil.java         # REV config-retry helper (PhoenixUtil's twin)
│   ├── LoggedTunableNumber.java · LoggedTunableBoolean.java
│   ├── TunableSpec.java       # one tunable's metadata (label, unit, range, safety)
│   ├── TuningManifest.java    # publishes the whole tunable surface (TUNING-PROTOCOL.md)
│   ├── TuningSwitch.java      # the runtime live-tuning switch (default OFF; FMS forces it off)
│   ├── BootSeed.java          # "is this a power cycle or a redeploy?" encoder-seed guard
│   ├── PhoenixUtil.java       # config-retry helper
│   └── Elastic.java
├── auto/                      # compose an autonomous routine at an event, no redeploy
│   ├── AutoComposer.java      # the NT surface, validation, persistence, chooser option
│   ├── AutoCatalog.java       # what this robot HAS: deployed paths, trajectories, actions
│   ├── AutoAction.java        # one named action + the parameters the robot clamps
│   └── AutoStep.java · AutoRoutine.java
└── subsystems/
    ├── swerve/{Swerve, GyroIO, GyroIOPigeon2, Module, ModuleIO, ModuleIOTalonFX, ModuleIONeo, ModuleIOSim, PhoenixOdometryThread}
    ├── elevator/{Elevator, ElevatorIO, ElevatorIOTalonFX, ElevatorIONeo}
    ├── arm/{Arm, ArmIO, ArmIOTalonFX, ArmIONeo}
    ├── wrist/{Wrist, WristIO, WristIOTalonFX, WristIONeo}
    ├── turret/{Turret, TurretIO, TurretIOTalonFX, TurretIONeo}
    ├── shooter/{Shooter, ShooterIO, ShooterIOTalonFX, ShooterIONeo}
    ├── intake/{Intake, IntakeIO, IntakeIOTalonFX, IntakeIONeo}
    ├── indexer/{Indexer, IndexerIO, IndexerIOTalonFX, IndexerIONeo}
    ├── endeffector/{EndEffector, EndEffectorIO, EndEffectorIOTalonFX, EndEffectorIONeo}
    ├── climber/{Climber, ClimberIO, ClimberIOTalonFX, ClimberIONeo}
    ├── vision/{Vision, VisionIO, VisionIOLimelight, VisionIOPhoton}
    └── leds/LEDs.java        # output-only: no IO layer needed
src/main/deploy/
├── elastic-layout.json
├── pathplanner/  # settings, navgrid, Example (1m+180) + the "Swerve Tests" suite
└── choreo/Demo.traj
src/test/java/frc/robot/  # RobotContainer/Choreo/ElevatorSim/AutoLogOutput/AutoPreview/AimingCalculator/SwerveUnit tests
```

---

## The single Constants file

All tunable numbers live in [`Constants.java`](src/main/java/frc/robot/Constants.java),
grouped by subsystem. The swerve constants (gains, gear ratios, module CAN IDs +
CANcoder offsets, module positions/kinematics, and the `MODULE_MOTOR` switch) are
in `Constants.SwerveConstants` - copy the numbers Tuner X reports into the fields
there. Each mechanism section has a `MOTOR_TYPE` (KRAKEN/NEO) switch. A CAN ID map
and the REAL/SIM/REPLAY `Mode` enum are here too. Every value carries units + an
`ADD` / `VERIFY` / `TUNE` marker.

---

## What to change when something is wrong

The `TUNE` markers say *which numbers are tunable*. This says *which one to reach
for*, given a symptom you can see from the driver station. Work down the table:
the rows are roughly in the order a season needs them, and a later row is not
worth touching until the earlier ones are right.

Every row here can be changed **live, without a redeploy**: flip the **Live
Tuning** switch on the Elastic Testing tab, watch the matching readout in
AdvantageScope or Elastic, and when you are happy **paste the number into
`Constants.java` and switch live tuning back off**. Values typed on a dashboard
live only in the robot's memory and are gone at the next reboot, so you do not
have to remember which ones you moved: the robot writes the list for you at
`/Tuning/_Snapshot`, naming the constant each number belongs in. The whole
workflow, including what is safe to change while the robot is moving, is
[Live tuning](#live-tuning) below.

| What you see | Knob | Which way | Watch |
|---|---|---|---|
| Robot creeps or drifts when the sticks are centered | `OperatorConstants.TRANSLATION_DEADBAND` | Up, a little at a time | `Swerve/ModuleStates` |
| Drives fine but odometry drifts over a match | `SwerveConstants.WHEEL_RADIUS_METERS` | Drive a measured 3 m; scale by (real ÷ reported) | `Swerve/OdometryOnlyPose` |
| Wheels fight each other / robot shudders | `SwerveConstants.TURN_kP`, then `TURN_kD` | kP down first, then kD up | `Swerve/ModuleStates` |
| Path following lags behind the path | `AutoConstants.TRANSLATION_kP` | Up, 1.0 at a time | `Draggables/ActivePath` vs `Swerve/Pose` |
| Path asks for more than the robot can do | `settings.json` `driveCurrentLimit`, `robotMass`, `robotMOI` | Make them the real values; the sync test pins the rest | `./gradlew test` |
| Arm or elevator sags below its target | `kG` for that mechanism | Up until it holds still with `kP` at 0 | `Arm/TargetDeg` vs the measured angle |
| Arm or elevator oscillates around its target | `kD` up, or `kP` down | Change one at a time | the same pair |
| "At target" flickers true while still moving | `AT_TARGET_MAX_VELOCITY` | Down | the mechanism's velocity input |
| Mechanism moves in slow motion under MAXMotion (NEO) | `MAXMOTION_PROFILE_TOLERANCE` | **Up**, because it is a lag bound, not a deadband | applied volts |
| A mechanism gets hot or a gearbox strips | that mechanism's `STATOR_CURRENT_LIMIT` | Down | `.../StatorCurrentAmps` in the log |
| Intake stops picking up and the roller sits still | `IntakeConstants.ROLLER_STALL_CURRENT_AMPS` | Down until `Intake/Jammed` fires on a real jam | `Intake/Jammed`, `Intake/Unjamming` |
| Intake reverses when nothing is stuck | `ROLLER_STALL_CURRENT_AMPS` up, or `ROLLER_STALL_DEBOUNCE_SEC` up | Up | the same two |
| Every shot lands the same distance to one side | `ShooterConstants.LAUNCH_LEFT_OFFSET_METERS`, or a turret offset | `offset_deg = degrees(atan2(meters_of_miss_to_the_RIGHT, distance))` | `Superstructure/ShotDistance` |
| Shots fall short (or long) at **every** distance | the `Shooter/TrimRps` dashboard knob | Up for short, down for long; it is added to every commanded speed | `Shooter/Top RPS` |
| Shots fall short (or long) at **one** distance | the `DISTANCE_TO_FLYWHEEL_RPS` row nearest that distance | Up for short, down for long; add rows rather than stretching two | `Shooter/Top RPS` |
| Shots are wrong only past a certain range | add table rows out to that range | `Superstructure/ShotInTableRange` goes false when you are past the last row | that flag |
| The robot will not fire at all | look at `Shooter/AtSpeed`, `Turret/AtTarget`, `Turret/TargetClamped`, `Superstructure/ShotInTableRange` | whichever is false names the cause | all four |
| Firing stutters: one shot, pause, one shot | `ShooterConstants.AT_SPEED_DEBOUNCE_SEC` | Up (it holds the gate open through the dip a ball causes) | `Shooter/AtSpeed` |
| First shot of a volley misses, later ones are fine | `ShooterConstants.IDLE_RPS` | Up toward your slowest real shot speed | `Shooter/Top RPS` while in HOLD |
| Robot pose jumps on the field view | `VisionConstants.MAX_POSE_JUMP_SINGLE_METERS` | Down | `Vision/RejectCounts`, `Vision/LastRejectReasons` |
| Vision never corrects the pose | check `Vision/LastRejectReasons` first | it names the gate that is rejecting | the reject counters |
| Pose snaps every 2 seconds during a match | something else is rejecting good frames | fix that, not `POSE_JUMP_BYPASS_SEC` | `Vision/RejectCounts` |

---

## Live tuning

Every number in the table above can also be changed **from the dashboard, on a
robot that is switched on**, without a laptop, a rebuild, or a redeploy. It ships
**off**, and a team that never turns it on runs exactly the numbers in
`Constants.java`, every time. If that is you, skip this section; nothing here
happens by itself.

This part is written for the person turning the knob, who does not have to be the
person who writes Java. The machine-readable contract a dashboard is built
against is [`TUNING-PROTOCOL.md`](TUNING-PROTOCOL.md).

### Turning it on

| | |
|---|---|
| **Where** | The **Testing** tab of the shipped Elastic layout: a **Live Tuning** switch, a **Tuning Live** light beside it that says whether the robot agrees, and **Values Changed**, a count of how many numbers are no longer what the code says |
| **What that switch writes** | The boolean topic `/Tuning/_Control/Enable`. If you do not use Elastic, edit the same topic in Glass or AdvantageScope |
| **How you know it took** | The **Tuning Live** light turns orange (it is green when tuning is off, because off is the state you want to be in) and the driver station prints `[Tuning] Live tuning is ON`. If it did not take, the message names the lockout that stopped it |
| **How long it lasts** | Through a redeploy, so a tuning session does not mean flipping it back on ten times an afternoon. **Not** through a power cycle: a robot that has been switched off and on again is running exactly the code that was deployed to it |
| **On a field** | It cannot be turned on. Attaching an FMS forces the switch off, erases the request, and holds it there for the whole match. When the FMS lets go the switch is still off, and turning it back on is a thing a person does on purpose |

There is no step to add and no file to create. The switch exists on every build
unless somebody sets `LoggingConstants.TUNING_AVAILABLE = false`, which removes
live tuning from the deployed code entirely and is the right answer for a
competition build if you want that guarantee written down rather than remembered.

### What you can change

Everything a team adjusts at an event: gains, feedforwards, setpoints and
presets, speeds, tolerances, debounce times, current limits, soft limits. In
[`Constants.java`](src/main/java/frc/robot/Constants.java) each one carries a
`LIVE` marker. On the robot each one is a NetworkTables topic under `/Tuning/`,
named after the mechanism that owns it: `/Tuning/Shooter/kP`,
`/Tuning/Arm/MaxVelocity`, and so on.

You are not expected to know what `/Tuning/Shooter/kP` means. Each value is
published with a plain name ("Shooter P gain"), its unit, the range the robot will
accept, and one line of English describing what it does and which way to move it.
It also carries a group named after **what the robot is doing**, not after a Java
class: `Driving`, `Picking up game pieces`, `Reaching and placing`, `Shooting`,
`Climbing`, `Seeing the field`, `Lights`. A dashboard that reads
`/Tuning/_Manifest` builds its whole panel out of that, so the panel always
matches the code actually running on the robot in front of you, and the person
using it does not have to know which subsystem a knob lives in.

What is **not** tunable: gear ratios, wheel sizes, CAN IDs, motor inversions,
encoder offsets, frame dimensions. Those describe what the robot *is*, and are
marked `FIXED`. Changing one from a dashboard makes the code stop matching the
robot, with nothing in source control to say why.

### What is safe to change while the robot is moving

| Kind of number | Examples | What happens if you change it while enabled |
|---|---|---|
| Gains, feedforwards, setpoints, speeds, tolerances, trims | `Shooter/kP`, `Arm/MaxVelocity`, `Shooter/TrimRps`, `Intake/StallCurrent` | Applied immediately. This is the point of live tuning; a gain you cannot change while the mechanism is running is a gain you cannot tune |
| Current limits and soft limits | `Arm/StatorCurrentLimit`, `Elevator/MinPosition`, `Turret/MaxAngle` | **Held, not applied.** The robot takes it at the next disable. Changing a current limit or a soft limit on a moving mechanism is how a gearbox gets stripped, so the robot refuses rather than trusting the dashboard |

A dashboard built on the manifest knows which is which and says "pending" instead
of pretending. The robot enforces it either way.

Two more things the robot does no matter what any dashboard does. Every number is
**clamped to its range on the robot**, so a slider dragged to the end, a units
mix-up, or a client with a bug cannot reach a mechanism with a wild value. And
**typing a number never moves anything**: a mechanism picks up a new value the
next time it was going to act anyway. There is no button on any of this that
commands a motor.

### Keeping a number you found

A live edit lives in the robot's memory and is **gone at the next reboot**. That
is on purpose: a number that exists only because somebody typed it is invisible
state, is not in source control, and was never reviewed. But a good number found
at 11pm in a pit has to survive, and the path is short:

1. Tune until you like it. Watch `/Tuning/_Applied/<name>`, which is what the
   robot is really using, not the box you typed in.
2. Read **`/Tuning/_Snapshot`**. The robot keeps a plain-text list of every value
   that differs from the deployed code, and names the constant each one belongs
   in. Open it in Glass or AdvantageScope (it is a multi-line string, which is why
   it is not on the Elastic layout) and copy it, or photograph it. It is written
   into the match log as well, so a team that packed up without copying it can
   still get the numbers back afterward.
3. Paste each number into the constant the snapshot names, in `Constants.java`.
4. Turn the switch off, `./gradlew test`, deploy.

Until you do step 3, the robot is running something the code does not say. It
tells you so: the driver station names each value as it moves, `Values Changed`
counts them, and an alert stays up while the count is above zero, **including
after tuning has been switched back off and including on the field**. Values
already applied are not reverted when the FMS attaches, because a team that tuned
a gain in the pit should play the match with the gain they tuned rather than
having it change under them at the worst possible moment. That is a convenience
and a hazard at the same time, which is exactly why the count is on the dashboard.

### The three constants

In `LoggingConstants`. You almost certainly want all three left alone.

| Constant | Ships | What it does |
|---|---|---|
| `TUNING_AVAILABLE` | `true` | `false` removes live tuning from the build. No control topic is published, so there is nothing on the network for anything to write to |
| `TUNING_MODE` | `false` | Where the runtime switch starts on a freshly powered robot. It is no longer the on/off switch itself |
| `TUNING_SURVIVES_POWER_CYCLE` | `false` | `true` makes the switch outlive a power cycle. For a long bench session on one mechanism, and nothing else |

---

## Example mechanisms

Every powered mechanism is a package with an IO trio + a NEO variant (`XxxIO` +
`XxxIOTalonFX` + `XxxIONeo` + `Xxx`). Each is a self-contained example of a
different control pattern - copy the closest one:

| Mechanism | Pattern it teaches |
|---|---|
| **Elevator** | Linear position (inches); dual-motor **follower**; Motion Magic + static gravity; `ElevatorSim` |
| **Arm** | Rotational position (degrees); Motion Magic; **cosine gravity**; `SingleJointedArmSim` |
| **Wrist** | The end-effector pitch joint - a second rotational-position copy (arm+wrist coordination) |
| **Turret** | Limited-travel aiming; `PositionVoltage`; chassis-omega feedforward; `DCMotorSim` |
| **Shooter** | Closed-loop **velocity**; kV/kS feedforward; one-sided, both-edges-debounced "at speed" gate; `FlywheelSim` |
| **Intake** | Combined Motion Magic pivot + open-loop roller, with automatic jam detection and a reverse burst |
| **Indexer** | Open-loop conveyor roller |
| **End Effector** | Roller claw/gripper: grab / hold / release |
| **Climber** | Position in mechanism rotations; brake mode; soft limits |
| **LEDs** | CANdle, state-driven; output-only (no IO layer) |

---

## Sensor catalog

By design **no subsystem reads a sensor.** Mechanisms are pure actuators and the
state machine advances on operator input by default.
[`Sensors.java`](src/main/java/frc/robot/Sensors.java) is a **reference catalog**:
for every popular FRC sensor it gives an integration note and ready-to-paste code
(in comment blocks, so it compiles with zero extra dependencies and nothing runs
until you choose to add it):

beam break · limit switch · **CTRE CANrange** (ToF) · **REV Color Sensor V3** ·
ultrasonic (analog) · **REV Through Bore** absolute encoder · **CTRE
CANcoder** · analog potentiometer · **Grapple LaserCAN** · **Playing With Fusion
ToF** · IMU note.

Entries that 2027 changes carry a note saying so, because a sensor choice is a
purchase and a purchase is hard to undo. See [Moving to 2027](#moving-to-2027).

Each entry says exactly **what to change** (channel/CAN ID, polarity, scale,
vendordep) and - for deterministic replay - how to log the reading through an IO
`@AutoLog` inputs struct. The general recipe (add to an IO, expose a getter, use it
in a Superstructure transition, wire "has piece" into the LEDs) is at the top of
the file.

---

## Shoot-on-the-move

[`util/AimingCalculator.java`](src/main/java/frc/robot/util/AimingCalculator.java)
turns the robot's **pose, field velocity, field acceleration**, and a **3D target**
(x, y, height) into the turret angle, flywheel speed, and launch angle that hit the
target **while the robot is moving**. It iteratively solves for a "virtual target"
that leads the shot by the release velocity times the projectile's flight time
(the ball is ballistic after release; acceleration is used only to project the
release velocity over the short solve→release latency), including the tangential
velocity chassis rotation adds at an off-center launcher. Distance →
flywheel / launch-angle / flight-time come from lookup tables you fill from test
shots (`ShooterConstants`). The math is game-agnostic; the target position is an
input. The `AIM`/`SHOOT` states feed it live drivetrain data and apply the result
to the turret (with an omega feedforward to stay field-locked) and flywheels.

**It refuses shots it cannot make.** `SHOOT` feeds a piece only when the flywheel
is at speed, the turret is on target, the turret aim was **not clamped** to a
travel limit, and the distance is **inside** the lookup tables' rows. The last two
matter because both failures look like success: a turret asked to point outside
its travel trims the request and then reports being on target against the trimmed
number, and an `InterpolatingDoubleTreeMap` hands back its end row for any
distance past the last one you measured. In both cases the mechanism converges
perfectly on a command that misses. Holding the piece and driving somewhere the
shot exists is the better play, and each of the four conditions is logged so
"why won't it shoot" is answerable from the match log.

---

## Vision: Limelight or PhotonVision

Both backends live in `subsystems/vision`. Pick one with a single constant:

```java
// Constants.VisionConstants
public static final Backend BACKEND = Backend.LIMELIGHT; // or Backend.PHOTONVISION
```

RobotContainer builds `VisionIOLimelight` or `VisionIOPhoton` accordingly; fill in
the matching config. Both produce logged, replayable pose observations that
`Vision` fuses into odometry with a shared distance/tag-count trust model.

**Every rejected frame is named and counted** (`Vision/LastRejectReasons`,
`Vision/RejectCounts`), so "vision is broken" becomes "camera 0 rejected 340
frames for OUT_OF_BOUNDS". The last gate, `POSE_JUMP`, is the only one that
compares a frame against where the robot already thinks it is: a single frame
should never teleport the robot, and a confident-but-wrong solve passes every
other check. It steps aside after `POSE_JUMP_BYPASS_SEC` with nothing accepted,
so a robot placed somewhere odometry does not expect can still find itself.

**Localizing while disabled (match setup).** So the drive team can place the robot
using the tags before the match, the estimated pose is driven by vision *while
disabled*: `VisionIOLimelight` reads **MegaTag1** (a full field solve including
heading, straight from the tags) when disabled and **MegaTag2** (gyro-assisted,
stable while driving) when enabled, and `Vision` trusts the vision heading while
disabled so the estimate converges to the true field pose. The Elastic field shows
it live in either state - see the auto section for how this makes autos tolerant of
a slightly-off placement.

---

## Utilities

- **`LoggedTunableNumber` / `LoggedTunableBoolean`** - tune a gain / toggle a flag
  live from the dashboard (logged/replayed); poll `hasChanged()` to re-apply.
  Every read is clamped to the declared range **on the robot**, so a bad client
  cannot reach a mechanism with an out-of-range number.
- **`TunableSpec` + `TuningManifest`**, the metadata that turns a bare
  NetworkTables key into a control somebody who does not write Java can safely
  use: label, group, unit, min/max/step, default, whether it is safe to change
  while enabled, and one line of English. The robot publishes the whole list as
  JSON so a dashboard can build its panel from the code that is actually running.
  The contract, including what a client must and must not do, is
  [`TUNING-PROTOCOL.md`](TUNING-PROTOCOL.md);
  [`Shooter.java`](src/main/java/frc/robot/subsystems/shooter/Shooter.java) is the
  worked example.
- **`TuningSwitch`**, the single answer to "is live tuning on right now". It
  defaults OFF, is flipped at runtime by writing `/Tuning/_Control/Enable` rather
  than by a redeploy, survives a code restart but not a power cycle, and is forced
  off and held off by an attached FMS. See [Live tuning](#live-tuning).
- **`AllianceFlipUtil`** - define field positions for BLUE and wrap them in
  `apply(...)` to get the RED coordinates (defers to PathPlanner's field symmetry,
  so it flips the same way your paths do). Used for the shoot-on-move target.
- **`AutoAlign` + `LocalADStarAK`** - generic pathfind-to-any-`Pose2d` using
  PathPlanner's obstacle-aware pathfinder, made AdvantageKit-replay-safe.
- **`PhoenixUtil.tryUntilOk(...)`** - retry a device config apply on a busy CAN bus.
- **`BootSeed.isFreshPowerCycle(...)`**, the guard every mechanism asks before
  seeding its encoder at boot, so redeploying code with the arm raised does not
  silently redefine where "raised" is.
- **`GeomUtil`** - `Pose2d`↔`Transform2d` conversions, twist scaling, pose distance.
- **`EqualsUtil.epsilonEquals(...)`** - safe floating-point / pose comparisons.
- **`RobotState`** - a thread-safe global snapshot of the estimated pose + speeds
  (published by the drivetrain), so code can read it without a `Swerve` reference.
- **`PhoenixOdometryThread`** - the high-frequency odometry signal sampler (above).
- **`AimingCalculator`**, **`AllianceFlipUtil`**, **`Elastic`** - as above.

---

## Controls

Controllers are **polled** (no bindings). See the header of
[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java).

**Driver (0):** left/right stick = drive + rotate (scaled); A hold = X-lock brake;
Left bumper = zero heading; (test mode) Back/Start + X/Y = SysId.

**Operator (1):** A / B / Start = INTAKE / HOLD / IDLE; Y / X / Back (hold) = AIM /
SHOOT / EJECT; D-pad down/left/up = SCORE_LOW / MID / HIGH - then **hold X to
release the piece** once the mechanisms arrive; Right/Left bumper = climber
DEPLOY / CLIMB; left/right stick Y = MANUAL elevator / arm; (test mode)
Back/Start + Y/X = elevator SysId.

---

## Autonomous + the swerve test suite

PathPlanner and Choreo feed the **same** chooser (`SmartDashboard/Auto Mode`).
PathPlanner autos live in `deploy/pathplanner/autos`; drop Choreo `.traj` files in
`deploy/choreo` and they appear as **"Choreo: &lt;name&gt;"**. Named commands are
thin state-setters. Keep `settings.json` in sync with your robot (mass, MOI,
modules, `maxDriveSpeed`).

**Compose one at an event, without a redeploy.** Alongside the `.auto` files
there is a third source: type an ordered list of steps into the NetworkTables
string `/Auto/Composer/Steps`, one step per line, and it becomes a
**Composed Routine** entry in the same chooser.

```
# Two piece, left side. Composed in the pit.
path: Example Path
action: Aim
action: Shoot
action: Wait(0.5)
choreo: Demo
```

The robot publishes what it actually has to pick from (`/Auto/_Available/Paths`,
`/Auto/_Available/Choreo`, `/Auto/_Available/Actions`) and, in
`/Auto/_Composed/Report`, plain English about the routine it accepted or exactly
which line it could not use. A routine that does not validate runs **nothing**
rather than part of itself; nothing is accepted while the robot is enabled or
while an FMS is attached; every action parameter is clamped by the robot; and the
routine is saved on the roboRIO so it survives a power cycle. **The default is
off**: with nothing composed there is no extra chooser entry and the chooser
behaves exactly as it did. `AutoComposer.AVAILABLE = false` compiles the whole
feature out for a competition build.

**Preview before you enable.** Selecting an auto draws its whole path on the
Elastic field **while disabled** (like Team 4738's path viewer), so the drive team
can sanity-check it before the match. `RobotContainer.getAutoPreviewPoses()` reloads
the selected auto's poses on change (alliance-flipped to match) and `Dashboard`
publishes them; the poses are also logged under `Draggables/AutoPreview`.

**Start from vision, then course-correct.** The autos no longer snap odometry to a
nominal start (`"resetOdom": false` in every `.auto`). Instead
`getAutonomousCommand()` seeds the start pose **only if vision has no recent fix**;
with a tag fix it keeps the (accurate) vision pose and lets the holonomic controller
drive the **absolute** field path to the final destination - so a slightly-off
placement still finishes on target, and continuous vision keeps correcting through
the run. Without vision it falls back to the path's start pose, so shop testing
still works.

**The "Swerve Tests" folder is a diagnostic suite** - run each to isolate a
different failure mode and tune gains, instead of only the `Example Auto`
(1 m forward + 180° accuracy test):

| Auto | What it does | What a failure tells you |
|---|---|---|
| **Straight 3m** | drive +X 3 m, no rotation | ends off to a side → module offset / steer inversion / drift; overshoots the 3 m → translation `kP` too low/high |
| **Strafe 2m** | pure +Y strafe | curls or under/over-shoots → module invert / offset error |
| **Rotate In Place** | ~stationary, rotate 270° | overshoot/oscillation → rotation `kP`/`kD`; wrong amount → gyro / `RotationsPerSecond` scaling |
| **Drive And Spin** | drive 3 m while spinning 360° | wobble/lag → holonomic controller gains, drive feedforward, or steer response |
| **Square** | 3 m square back to start | doesn't return to start → odometry error: wheel radius, module positions, or gyro drift |
| **Accel Sprint** | 4 m at high accel | brownouts / can't keep up → current limits, `kA`, wheel COF, or `maxDriveSpeed` set too high |
| **Full Suite** | straight → strafe → rotate → square, with pauses | a quick end-to-end sanity sweep |

Workflow: run **Straight 3m** and **Rotate In Place** first to dial translation/
rotation `kP` in `AutoConstants`, then **Square** to validate odometry, then the
rest.

---

## Dashboard, logging & replay

- **Elastic:** all publishing is centralized in `Dashboard.java`. Load the layout
  once with `File → Load Layout From Robot` (the robot serves it on port 5800). The
  robot auto-switches tabs per mode. The **Field** widget shows the live robot pose
  (vision-driven even while disabled), the **selected auto's path** (while disabled),
  the **path PathPlanner is actively following** - autos *and* the obstacle-aware
  pathfinder (`AutoAlign`) - plus its **target pose**.
- **Live tuning:** every closed-loop mechanism publishes its gains, limits and
  setpoints under `/Tuning/<Mechanism>/` (plus a `Shooter/TrimRps` field-trim
  knob). Nothing is accepted until somebody turns the runtime switch on by writing
  `/Tuning/_Control/Enable` (the **Live Tuning** toggle on the Testing tab); edits
  then re-apply through the IO seam (`setGains`) without a redeploy, are
  logged/replayed, and are **locked out whenever the FMS is attached**, which also
  forces the switch itself back off. The robot also publishes a machine-readable
  manifest of every tunable (`/Tuning/_Manifest`), the value it is *actually*
  using after clamping (`/Tuning/_Applied/<key>`), and a paste-ready
  `/Tuning/_Snapshot` of everything that differs from the deployed code, which is
  how a good number becomes a committed constant. For the person turning the knob
  see [Live tuning](#live-tuning); the client contract is
  [`TUNING-PROTOCOL.md`](TUNING-PROTOCOL.md). The Elevator also carries the
  mechanism **SysId exemplar** (operator Back/Start + Y/X in Test mode; drive
  SysId is on the driver's controller).
- **Health alerts + Ready:** disconnected motors/gyro/modules/cameras (each named),
  latched brownouts, sustained CAN >90%, loop overruns, unknown alliance, missing
  controllers, and dirty-build deploys all raise WPILib Alerts; `Driver/Ready` and
  `Driver/VisionReady` booleans give the drive team one staging light. Logs carry
  git SHA/branch/dirty + build date metadata (generated by `build.gradle`).
- **AdvantageScope:** every subsystem logs its IO inputs + outputs via AdvantageKit.
  In REAL/SIM the data streams over **NetworkTables** (NT4Publisher) and writes a
  `.wpilog`; connect AdvantageScope to the robot or open the log.
- **Automatic output logging:** subsystem outputs are logged with AdvantageKit's
  **`@AutoLogOutput`** annotation on the getters (e.g. `Arm.getTargetDegrees()`,
  `Swerve.getPose()`), not hand-written `Logger.recordOutput(...)` calls - the
  `AutoLogOutputManager` finds them by walking the robot object graph, so they log
  (and replay) every loop automatically. `IO` inputs use `@AutoLog` the same way.
  `AutoLogOutputTest` asserts the whole annotated surface actually reaches the log.
- **`Draggables/` folder (AdvantageScope 3D):** one log table gathering every
  field-space pose worth dropping into AdvantageScope's 3D (or 2D) field -
  `RobotPose` / `RobotPose3d`, the articulated `Components` (+ a `ZeroedComponents`
  reference) for the robot model, the alliance-flipped `AimTarget`, the selected
  auto's `AutoPreview`, and the live `ActivePath` / `TargetPose` from PathPlanner.
  Expand it, multi-select, and drag them all onto the field at once (see Team
  4738). Built in [`Dashboard.java`](src/main/java/frc/robot/Dashboard.java), all
  autologged; `AutoLogOutputTest` asserts every key reaches the log.
- **Replay:** set `SIM_MODE = REPLAY`, point it at a `.wpilog` (or use
  `./gradlew replayWatch`), and the whole robot re-runs against the log with time
  driven by the log - add an `@AutoLogOutput` getter (or a `Logger.recordOutput(...)`
  call) and it appears retroactively. A 2D `Mechanism2d` is also published for Glass.

---

## Simulation & tests

`./gradlew simulateJava` runs the full robot in the Sim GUI. Each mechanism's
physics advances **inside its hardware IO** (`updateInputs`) - the TalonFX IOs
via `TalonFXSimState` and the NEO IOs via REV's `SparkSim`, so SIM honors
`MOTOR_TYPE` and both vendor paths are exercised - and setting a `SuperState`
actually moves the mechanism; watch it in the `Mechanism2d`, the 3D view, or
AdvantageScope. The drivetrain runs on `ModuleIOSim` (WPILib `DCMotorSim` per
module), so the robot drives and its odometry tracks in sim.

`./gradlew test` (also run by `build`):
- **`RobotContainerTest`** - the whole robot + state machine wires up and full
  loops run (catches bad CAN IDs, missing deploy files, wiring bugs).
- **`ChoreoTrajectoryTest`** - a real `.traj` loads through PathPlanner's parser.
- **`ElevatorSimTest`** - the elevator IO sim drives the carriage and the hold latches.
- **`AutoLogOutputTest`** - drives real logging cycles and asserts every subsystem's
  `@AutoLogOutput` outputs + the whole `Draggables/` folder actually reach the log
  (guards the reachability the annotation scan depends on).
- **`AutoPreviewTest`** - the shipped `.auto` / `.traj` options resolve to drawable
  path poses (the auto-path preview + start-pose seeding), and unknown/null options
  degrade to empty instead of throwing.
- **`AimingCalculatorTest`** - shoot-on-the-move physics: the aim lead is release
  velocity × flight time, and robot acceleration is never integrated over the flight.
- **`SwerveUnitTest`** - `DRIVE_kV` matches max speed in wheel-radian units (guards
  the rotor-vs-wheel gain trap) and `Module.runSetpoint` never mutates the caller's
  logged setpoint.
- **`CanIdMapTest`** - every `*_ID` constant (found by reflection) is unique and in
  the Phoenix 0-62 range, with the offending field named on failure.
- **`PathPlannerSettingsSyncTest`** - `pathplanner/settings.json` (read by
  PathPlanner at runtime) agrees with `SwerveConstants`: max speed, wheel radius,
  gearing, module positions, and the drive motor type and current limit that
  PathPlanner sizes its acceleration limits from. That last pair is the one that
  catches the one-constant motor switch.
- **`ShotRefusalTest`**, the two ways a shot can be impossible while everything
  else reports ready (an aim angle clamped to the turret's travel, a distance past
  the last row of the lookup tables) are both reported rather than silently
  trimmed, so the gate can refuse instead of throwing a game piece away.
- **`TunableSpecTest`**, the tuning protocol's metadata layer, which is where a
  mistake is silent: a declared range that does not contain its own shipped
  default, a declared entry nobody wrote a description for, an infinite bound and
  a key that collides with the protocol's own topics must all fail loudly at
  construction, every manifest entry must name the topic that reports what the
  robot is really using, and the old two-argument constructors must still produce
  a finite range the robot enforces.

A GitHub Actions workflow ([.github/workflows/build.yml](.github/workflows/build.yml))
runs `./gradlew build` - all of the above - on every push and pull request.

Tests fork one JVM per class (`forkEvery = 1`) because simulated CAN devices reject
duplicate IDs within a process.

---

## Adding / removing a mechanism

**Add:** copy the closest `subsystems/<name>` package (rename the class + IO,
give it unique CAN IDs + a Constants section - `CanIdMapTest` will fail loudly on
a duplicate), construct it in `RobotContainer` with the REAL/SIM/REPLAY IO
selector, **call its `periodic()` from `RobotContainer.periodic()` and its
`stop()` from `setDisabled()`** (forgetting either leaves a silently-dead or
never-stopped subsystem), add a safe default for it at the top of
`Superstructure.applyState` and drive it from a `SuperState`, and add its
telemetry + disconnect alert to `Dashboard`.

**Remove:** delete the package, its field + IO selection + state handling in
`RobotContainer`/`Superstructure`, its `Dashboard` lines, and its `Constants`
section.

---

## Dependencies

| Library | Version | Purpose |
|---|---|---|
| WPILib / GradleRIO | 2026.2.1 | Core FRC framework |
| Phoenix 6 | v26 | Kraken X60 / TalonFX, CANcoder, Pigeon 2, CANrange, CANdle |
| PathPlannerLib | 2026.1.2 | Autonomous paths + pathfinding; loads Choreo `.traj` |
| AdvantageKit + akit-autolog | v26 | Logging & **deterministic replay** (`@AutoLog`, IO layers) |
| REVLib | 2026 | NEO / Spark MAX (the `XxxIONeo` motor option) |
| PhotonVision (photonlib) | v2026 | Alternative AprilTag backend |
| LimelightHelpers | vendored | Limelight interface (LLOS 2026.0+) |

---

## Moving to 2027

The 2027 season replaces the roboRIO with **SystemCore**: a Raspberry Pi CM5
running real-time Linux, with multiple CAN buses, Smart IO, and an onboard IMU.
Two separate things change, and only one of them is a code problem.

**The code move is mechanical.** Java packages move from `edu.wpi.first` to
`org.wpilib`, C++ namespaces from `frc::` to `wpi::`, and the project moves to
Java 25 with a new Driver Station. Team 3476 published a migrator at
[github.com/FRC3476/2027-Migrator](https://github.com/FRC3476/2027-Migrator) that
does the package rewrite for you. In this template that is 58 files of import
lines and nothing else. To see the count for your own copy after you have added
your code, search it: `grep -rl "edu.wpi.first" src --include=*.java`.

**The hardware decisions are not.** SystemCore drops a list of things the roboRIO
had. The ones a small team plausibly owns: **SPI IMUs** (the navX2-MXP and the
ADIS/ADXRS parts, along with SPI itself), the **WPILib ultrasonic** ping/echo
class, **relays**, **servos**, and the **analog gyro**. A part that will not plug
into next year's controller is not fixed by any migrator, so this is a purchasing
question, and it has to be answered before the order goes in.

**Where this template stands.** Everything it drives is CAN (Kraken X60 /
TalonFX, Spark MAX, CANcoder, Pigeon 2, CANdle) or NetworkTables (vision), so
nothing in the build touches removed hardware. An all-CAN design is the cheap
answer to SystemCore and worth copying. The only exposure is the
[sensor catalog](src/main/java/frc/robot/Sensors.java), which is comments, and its
affected entries now carry a note. Work through
[`SYSTEMCORE.md`](SYSTEMCORE.md) before you buy sensors for 2027.

**The template stays on 2026 until the vendors move.** All six vendordeps
(AdvantageKit, PathPlannerLib, Phoenix 6, REVLib, photonlib, WPILibNewCommands)
declare `frcYear: 2026`, and none can move until its vendor publishes a 2027
release. That, not the package rename, is what gates the migration. A
half-migrated project is worse than a clearly-2026 one, so when your vendordeps
are ready, do the move on a branch. Alongside the migrator you will also touch
`build.gradle` (source/target compatibility 17 to 25), `settings.gradle`
(`frcYear`), `.wpilib/wpilib_preferences.json` (`projectYear`), the GradleRIO
version pin, the CI `java-version`, and probably the Gradle wrapper, since Java 25
needs a newer Gradle than Java 17 does.

---

## First-setup checklist

Everything, in the order a season actually needs it. If you are on your first
day, do [Start here](#start-here) and [The first hour](#the-first-hour) instead
and come back to this list once the robot drives.

- [ ] Team number + project name (see [Placeholders](#placeholders-and-your-team-number)); delete unused mechanism packages.
- [ ] Set each mechanism's `MOTOR_TYPE` and `SwerveConstants.MODULE_MOTOR` (KRAKEN/NEO).
- [ ] Fill every `ADD` (CAN IDs, presets, camera names, shooter target/tables).
- [ ] Confirm the CAN ID map matches your wiring; no duplicates on a bus.
- [ ] Verify every `VERIFY` (gear ratios, offsets, soft limits, inversions).
- [ ] Pick `VisionConstants.BACKEND` and fill its camera config (Limelight
      mountings go in `LIMELIGHT_ROBOT_TO_CAMERA` - pushed from code at boot).
- [ ] Set `VisionConstants.FIELD_CHOICE` to the EXPLICIT AprilTag layout for your
      event (welded vs AndyMark shift every vision pose; the choice is logged).
- [ ] Update `pathplanner/settings.json` to your real robot -
      `PathPlannerSettingsSyncTest` pins it to the Java constants.
- [ ] [Live tuning](#live-tuning) ships OFF and needs no redeploy to use. Flip the
      **Live Tuning** switch for a tuning session, paste the numbers you settle on
      back into `Constants.java` from `/Tuning/_Snapshot`, and switch it off again.
      For a competition build you can remove it from the code entirely with
      `LoggingConstants.TUNING_AVAILABLE = false`.
- [ ] Set each mechanism's `STATOR_CURRENT_LIMIT` (Kraken only) to something your
      motor and gearbox can survive for a few seconds. This is the limit that
      protects them, and the supply limit does not (see `ElevatorConstants`).
- [ ] If you have an intake, tune `ROLLER_STALL_CURRENT_AMPS` /
      `ROLLER_STALL_VELOCITY_RPS` by jamming it on purpose and watching
      `Intake/RollerStatorCurrentAmps` and `Intake/RollerVelocityRps`.
- [ ] Run the **Swerve Tests** suite; tune `AutoConstants` translation/rotation `kP`
      and validate odometry with **Square**.
- [ ] Tune every `TUNE` (SysId for swerve, per-mechanism gains, shooter tables).
- [ ] `./gradlew test` passes → `simulateJava` → deploy.

---

## Credits

The AdvantageKit IO-layer + deterministic-replay structure and the
`LocalADStarAK` pathfinder follow the patterns popularized by **Team 6328
(Mechanical Advantage)**, and the util / hardware-abstraction design here was
informed by **Team 4738 (Patribots)**. Adapt and enjoy -
and go win some matches.
