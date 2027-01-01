# Kinetic FRC Template (WPILib 2026, roboRIO)

> **Which season is this for?** WPILib 2026 and the **roboRIO**: practice, learning,
> and off-season events whose rules allow a roboRIO. It **cannot be used at official
> 2027 events**: FIRST requires every FIRST Robotics Competition team to use
> **Systemcore** in the 2027 season
> ([FIRST, September 23, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-pricing-and-availability),
> and [November 17, 2026](https://www.firstinspires.org/community-blog/2026-systemcore-on-sale-date-update)).
> There is no 2027 version of this template yet. See [Moving to 2027](#moving-to-2027).

Robot code lives in [`src/main/java/frc/robot/`](src/main/java/frc/robot).

A batteries-included, **state-based** Java robot template for FRC teams on
**WPILib 2026 and the roboRIO**, with **full AdvantageKit deterministic replay**.
It wires up the modern toolchain (swerve, PathPlanner and Choreo autonomous with
on-the-fly pathfinding, the Elastic dashboard, AdvantageKit logging for
AdvantageScope, physics simulation, and unit tests) and ships
**fill-in-the-blank example mechanisms** (elevator, arm, wrist, turret, shooter,
intake, indexer, end effector, climber, and CANdle LEDs), **Limelight or
PhotonVision** vision, **shoot-on-the-move** aiming, a **sensor catalog**, and a
**swerve test suite**.

**What is bolted on is one line each** in the `Constants.Hardware` block: the
drive and steer motors, the swerve module and its gear ratio, the absolute
encoder, the gyro, the mechanism motors, and the vision backend. Gear ratios,
wheel size, top speed, current limits, and the PathPlanner model that follow from
that hardware are worked out for you (`AUTO`), and a number you type always wins.
The swerve encoder offsets and motor directions are **measured on the robot** by a
short routine in Test mode, and the robot **refuses to drive** until they are.

> Version 1.0.2 · WPILib 2026 / GradleRIO 2026.2.1 · Java 17 · Phoenix 6 v26 ·
> REVLib 2026 · PathPlannerLib 2026 · AdvantageKit v26 · PhotonVision v2026.

**Who it is for.** An FRC team that programs in Java, has (or is building) a swerve
drivetrain, and wants a robot project that already logs, replays, simulates,
tunes, and checks itself, instead of assembling those pieces during build season.
A team that has never opened a robot project can follow
[Start here](#start-here) in order: about an hour and a half from nothing to a robot
driving in simulation, and about an hour more to make a real robot drive straight, once its
roboRIO, radio, and motor controllers are set up.

---

## Table of contents
- [Start here](#start-here)
- [The first hour on a real robot](#the-first-hour-on-a-real-robot)
- [The Hardware block and AUTO](#the-hardware-block-and-auto)
- [Swerve calibration](#swerve-calibration)
- [Test mode](#test-mode)
- [Placeholders and your team number](#placeholders-and-your-team-number)
- [What's included](#whats-included)
- [Architecture](#architecture)
- [Project structure](#project-structure)
- [What to change when something is wrong](#what-to-change-when-something-is-wrong)
- [Live tuning](#live-tuning)
- [Example mechanisms](#example-mechanisms)
- [Sensor catalog](#sensor-catalog)
- [Shoot-on-the-move](#shoot-on-the-move)
- [Vision: Limelight or PhotonVision](#vision-limelight-or-photonvision)
- [Controls](#controls)
- [Autonomous and the swerve test suite](#autonomous-and-the-swerve-test-suite)
- [AdvantageScope, Elastic, and replay](#advantagescope-elastic-and-replay)
- [Simulation and tests](#simulation-and-tests)
- [Kinetic](#kinetic)
- [Known limits](#known-limits)
- [Planned next](#planned-next)
- [Adding or removing a mechanism](#adding-or-removing-a-mechanism)
- [Updating your copy](#updating-your-copy)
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
| 7 | Deploy to the real robot | 15 min, plus the first setup of the laptop, roboRIO, radio, and firmware |

You can stop after step 6 and still have a robot that drives, logs, and runs an
autonomous, without owning a robot yet.

### 1. Install WPILib 2026 (30 to 45 minutes, mostly download)

Download the WPILib 2026 installer for your operating system from
<https://github.com/wpilibsuite/allwpilib/releases/tag/v2026.2.1> and run it. When it asks,
pick **Everything** and **Install for this User**.

The installer brings its own copy of VS Code and its own Java. That is on
purpose: this project builds with the Java that WPILib ships, because WPILib's
native libraries can crash a unit test on an older one.

A Mac or a Linux computer is enough for the code and the simulator. The FRC Driver Station and the
roboRIO Imaging Tool run **only on Windows 10 or 11**, so you need such a computer for the real robot
(step 7).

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

Rename the folder to something you will recognize, like `<team>-2026-Robot`. The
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

Windows PowerShell has no `grep`. There, use:

```powershell
Get-ChildItem -Recurse -File src, .wpilib | Select-String "0000-XXXX"
```

That one skips the README, so it prints nothing at all.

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
./gradlew build          # compile, then run every test
```

On Windows PowerShell that is `.\gradlew build`. On macOS and Linux, if you
downloaded the ZIP and see `Permission denied`, run `chmod +x gradlew` once.

The first build downloads the vendor libraries (Phoenix 6, REVLib, PathPlanner,
AdvantageKit, PhotonVision). After that, `./gradlew build --offline` works with no
connection at all.

**How to know it worked:** the last line is `BUILD SUCCESSFUL`, and
`build/reports/tests/test/index.html` lists every test class, all passing.

**If it fails, it is almost always one of these:**

| What the error says | What is wrong | What to do |
|---|---|---|
| `given for org.gradle.java.home is invalid` | [`gradle.properties`](gradle.properties) points Gradle at the Windows WPILib Java, and you are not on Windows or you installed elsewhere | Edit that one line to your own WPILib Java (`~/wpilib/2026/jdk` on macOS and Linux), or delete the line if `JAVA_HOME` is already that Java |
| `Plugin [id: 'edu.wpi.first.GradleRIO'] was not found` | WPILib 2026 is not installed, and there is no internet to download the plugin instead | Do step 1. The build also prints a warning naming the folder it looked in |
| `could not open '...jvm.cfg'`, or `JAVA_HOME is set to an invalid directory` | The `JAVA_HOME` setting on your computer names a Java that was removed, often an old Android Studio | Set `JAVA_HOME` to your WPILib Java (`C:\Users\Public\wpilib\2026\jdk` on Windows), or remove it, and open a new terminal |
| `Could not resolve` photonlib or akit-autolog | First build on a machine with no internet | Connect once, build once |

### 6. Drive it in simulation (10 minutes)

```bash
./gradlew simulateJava   # WPILib Sim GUI, with physics
```

One window opens, the Sim GUI, with the driver station controls inside it. To drive:

1. In the Sim GUI open **DS > Joysticks** and drag a controller, or one of the
   **Keyboard** entries if you do not have one, onto **Joystick[0]**.
2. Set **Robot State** to **Teleoperated**.
3. Push the left stick. On **Keyboard 0** that is W, A, S, and D, and Q and E turn
   the robot.
4. For the mechanisms, drag a second controller onto **Joystick[1]**. That is the
   operator's. (Or drag the only one you have from Joystick[0] to Joystick[1].)

**How to know it worked:** `AdvantageKit/RealOutputs/Swerve/Pose` in the Sim
GUI's NetworkTables view changes while you drive, and the mechanisms move when
you press the operator buttons on Joystick[1]. The console prints the hardware
report at boot (every `[Hardware]` line), and in simulation the swerve
calibration is not used, so the simulated robot drives without one.

Nothing in this step needs a real robot or real numbers, which is why it is the
step that proves the code is sound before the robot exists.

### 7. Deploy to the real robot (15 minutes, plus the first setup)

A new laptop and a new roboRIO need more first: the FRC Driver Station, the roboRIO
image for this season, and the radio setup. WPILib's
[2026 Zero to Robot guide](https://docs.wpilib.org/en/2026/docs/zero-to-robot/introduction.html)
covers all three. Use the 2026 guide for a roboRIO, not the newest one. Give your CTRE devices their
2026 firmware with Phoenix Tuner X, and your SPARKs theirs with
[REV Hardware Client 2](https://docs.revrobotics.com/rev-hardware-client-2). A SPARK with 2025 firmware
or older has to be updated in Recovery Mode first; that page says how. The Driver Station and the
imaging tool need Windows 10 or 11.

**Plug a FAT32 USB stick into the roboRIO.** The match log is saved there and nowhere else.
It needs at least 50 MB of free space. Without a stick, or with one that is full, write-protected, or
too slow to answer, a Driver Station warning and an alert say that no log is being saved. After you plug in a good one, restart the robot code. The stick is
checked only when the code starts.

Connect your laptop to the robot's radio, or a USB cable to the roboRIO, start
the FRC Driver Station, then:

```bash
./gradlew deploy         # build, send the code to the roboRIO, restart it
```

If the team number is still `0`, the deploy stops right away and says so, instead
of spending a minute looking for a roboRIO that does not exist.

**How to know it worked:** the Driver Station's **Robot Code** light turns green.
If the Hardware block names something impossible, the robot code stops at boot
and the Driver Station console lists every problem with the field to change
(see [The Hardware block and AUTO](#the-hardware-block-and-auto)).

The robot will not drive yet: the swerve has not been calibrated, and an alert
says so. That is [the first hour](#the-first-hour-on-a-real-robot).

### The rest of the commands

```bash
./gradlew build                   # compile + unit tests
./gradlew deploy                  # deploy to the roboRIO
./gradlew simulateJava            # WPILib Sim GUI, with physics
./gradlew test                    # unit tests only
./gradlew syncPathPlannerSettings # rewrite the derived keys of pathplanner/settings.json
./gradlew replayWatch             # watch for an AdvantageScope replay export and re-run it
```

---

## The first hour on a real robot

The shortest path from "the code runs" to "the robot drives straight." Do these
and skip everything else. Every value is in
[`Constants.java`](src/main/java/frc/robot/Constants.java).

| # | What | Where | How long |
|---|---|---|---|
| 1 | Name your hardware | `Constants.Hardware` | 5 min |
| 2 | Enter the CAN IDs | `SwerveConstants.FRONT_LEFT` through `BACK_RIGHT`, `PIGEON_ID` | 15 min |
| 3 | Measure the frame | `TRACK_WIDTH_METERS`, `WHEEL_BASE_METERS`, `ROBOT_MASS_KG`, the bumper size | 10 min |
| 4 | Read the boot report | the Driver Station console | 5 min |
| 5 | Calibrate the swerve | Test mode, disabled | 10 min |
| 6 | Test drive | nothing to edit | 15 min |

**1. Name your hardware.** Set `DRIVE_MOTOR`, `SWERVE_MODULE`, `MODULE_RATIO`,
`GYRO`, `MECHANISM_MOTOR`, and `VISION` in the `Hardware` block. The steer motor
and the absolute encoder follow the module (`AUTO`). See
[The Hardware block and AUTO](#the-hardware-block-and-auto).

**2. Enter the CAN IDs.** New devices all have ID 0. Give each one an ID of its own in CTRE Tuner X
(Kraken, Falcon, CANcoder, Pigeon 2) or REV Hardware Client 2 (NEO), with only one new device
connected at a time. If you use the map at the top of `Constants.java`, you have nothing to type here.
Otherwise read the device IDs off the bus, and fill in
`new ModuleConfig(driveId, steerId, cancoderId)` for each corner and `PIGEON_ID`.
If you type the same ID twice, `./gradlew test` fails and names the field that
clashed, so run it before you deploy. A named CANivore goes in
`Hardware.CANIVORE_NAME`.

**Turn the whole robot off and on, with every mechanism in its start position, after you
deploy** a changed start angle, gear ratio, direction, CAN ID, or motor type of a mechanism, or
a new or renamed mechanism. Until then that mechanism stays switched off, also after
another deploy, because its motor controller still counts with the old numbers.

**Do the same after you repaired the wire of a motor, or plugged one in, while the robot was on.**
The robot code switches the mechanism off by itself when its controller had no power for more than
about a second, or came back with another position. When the mechanism stood near 0, it notices
neither a shorter gap nor one while no code ran.

**3. Measure the frame.** `TRACK_WIDTH_METERS` is left wheel to right wheel and
`WHEEL_BASE_METERS` is front wheel to back wheel, both center to center of the
wheels. Weigh the robot with its battery and bumpers for `ROBOT_MASS_KG`. For most
SDS modules the wheel size and the gear ratios come from the module (`AUTO`); for
the others you type them (see the table under
[The Hardware block and AUTO](#the-hardware-block-and-auto)). Tread wears, so
measure a wheel and type `WHEEL_DIAMETER_METERS` once the robot drives.

**4. Read the boot report.** Deploy and read the Driver Station console. Every
resolved value is printed with where it came from (`5.357 derived (SDS_MK4I
L3_PLUS)`, `0.102 typed`), followed by notes and warnings. A warning also raises a
dashboard alert. An error stops the robot code with the full list. If you changed the
drive motor or the ratio, the report warns that `SwerveConstants.DRIVE_kV` is still
the old robot's number and prints the one to type until you have run SysId.

Then open the dashboard, because the alerts and the calibration buttons are there. **Elastic** comes
with WPILib: in VS Code, run **WPILib: Start Tool** and pick Elastic. Type your team number under
**Settings**, and load the layout with **File > Download From Robot** while you are connected to the
robot. Choose **Overwrite**. The **Setup** tab shows the alerts.

**5. Calibrate the swerve.** Put the Driver Station in **Test**, leave the robot
**disabled**, and follow the prompts. See [Swerve calibration](#swerve-calibration).

**6. Test drive.** This is the first time the motors get power, so prepare it:

- Put the robot on blocks, with all wheels off the floor. Secure it, so it cannot roll off.
- If mechanisms are fitted, first check each one by hand, as below, or unplug its motors.
  Also read its soft limits and start position in `Constants.java`. Nothing moves at enable
  while all sticks are centered. The first button moves mechanisms, and so does a light touch of an
  operator stick: it moves the elevator or the arm, turns the turret to 0, and retracts the intake.
  Lay the operator's controller down so that nothing touches it.
- Everybody steps back and keeps hands, hair, and sleeves away. Say "enabling" out loud.
- One person does nothing but watch the robot, with a finger on **Enter**: that
  **disables** it. The **Space bar** is the **emergency stop**. Use it when something is
  really wrong. Afterwards put every mechanism in its start position, and turn the
  **whole** robot off and on. Do not restart only the roboRIO (see [Known limits](#known-limits)).

Enable teleop, push the driver's left stick forward a little, and check that all four
wheels point forward and roll forward. Disable. Then put the robot on the floor with a
few meters of free space on every side, keep the finger on Enter, and push the stick
forward again.
`DRIVE_SPEED_SCALE` ships at `0.5`, which is deliberately slow. You are looking
for three things: forward is forward, the wheels do not fight each other, and
letting go stops the robot.

**Check each mechanism by hand, with the robot disabled.** The motors brake while the robot is on, so
move slowly, and never use a lever. If a climber or another mechanism with a high gear ratio does not
move, turn its motor shaft with the motor uncoupled from the mechanism, or leave its motor unplugged.
The shaft turns `GEAR_RATIO` times as far as the mechanism would. Turn the robot off and hold the
mechanism while you uncouple or couple a motor. After you couple it again, put the mechanism in its
start position before you turn the whole robot on, because the motor counted while it was turned alone.
This check tests `INVERTED`,
`GEAR_RATIO`, and the CAN ID without giving a motor any power. Turn the robot on with every
mechanism in its start position, and open the log values under `AdvantageKit` in
AdvantageScope or on the dashboard. Keep it **disabled**, move one mechanism by hand a
measured amount in its positive direction, and read its position. It must rise by that amount.

| Mechanism | Positive direction | For example | Value that must rise |
|---|---|---|---|
| Elevator | up | 2 inches | `Elevator/PositionInches` and `Elevator/FollowerPositionInches` (the [second motor](#known-limits)) |
| Arm | up | 20 degrees | `Arm/PositionDeg` |
| Wrist | up | 20 degrees | `Wrist/PositionDeg` |
| Turret | counterclockwise, seen from above | 30 degrees | `Turret/PositionDeg` |
| Climber | extending | half a turn of the drum | `Climber/PositionRotations`, by 0.5 |
| Intake pivot | deploying (down) | 20 degrees | `Intake/PivotPositionDeg` |

The shooter and the rollers count no position. Turn each one by hand in its positive direction: the
shooter so that it shoots, the indexer so that it feeds toward the shooter, and the end effector and
the intake roller so that they take a piece in. Its speed in the log (`Shooter/TopRps`, `Shooter/BottomRps`, `Indexer/VelocityRps`,
`EndEffector/VelocityRps`, and `Intake/RollerVelocityRps`) must then be positive. If it is negative,
change its `INVERTED` (for the shooter,
`TOP_INVERTED` or `BOTTOM_INVERTED`; for the intake roller, `ROLLER_INVERTED`).

If the value falls, change that mechanism's `INVERTED`. A small move hides a small error, so make it
as long as is safe, and measure it. If it moves by another amount, correct `GEAR_RATIO` (for the
elevator, also `INCHES_PER_DRUM_ROTATION`): count the teeth, and do not type a ratio that you worked
out from the move. If only the elevator's second value falls, change `FOLLOWER_OPPOSES_LEADER`
(see [Known limits](#known-limits)). If it does not move, check the CAN ID. After a change, deploy,
put every mechanism in its start position, turn the whole robot off and on, and check again. Move each mechanism back before you enable. Keep
fingers out of belts, chains, and gears, and hold a raised elevator or arm so that it cannot fall.

**The exception is a mechanism that takes its position from a CANcoder** (see entry 7 of the
catalog in `Sensors.java`). Its position is then right whichever way the motor turns, so this
check tests neither `INVERTED` nor `GEAR_RATIO`, and a wrong `INVERTED` drives the mechanism into
its hard stop. Follow the check in that entry. For a mechanism without a stick control, check the
motor's direction with the motor uncoupled from the mechanism.

If it drives but not straight, or turns the wrong way, the **Swerve Tests** autos
exist to tell you which number is wrong. Each one isolates a different failure:
see [Autonomous and the swerve test suite](#autonomous-and-the-swerve-test-suite).

### What to skip until later

| Skip for now | Why it can wait | Come back when |
|---|---|---|
| The example mechanisms (elevator, arm, wrist, turret, shooter, intake, indexer, end effector, climber, LEDs) | They are built with placeholder CAN IDs. On a real robot they raise "not responding" alerts for motors you do not have, which is expected and does not stop the drivetrain. `Driver/Ready` (**Robot Ready**) stays off for as long as one of these motors does not answer, so on a robot with only a drivetrain it never turns green | You have a real mechanism, and can copy the example closest to it |
| Vision (`VisionConstants`) | Odometry runs on the wheels and gyro alone. Vision only corrects it. Set `Hardware.VISION = VisionBackend.NONE` to turn it off | A camera is mounted and you can measure where it sits |
| Shoot-on-the-move (`AimingCalculator`, the `ShooterConstants` tables) | It needs a target position and lookup tables filled in from real test shots | You are shooting at something |
| PathPlanner autos | An auto is planned against the robot's mass, MOI, and speed, so leave the chooser on **None** until those are yours. Nothing else stops you: every shipped auto can be selected and run from the start. In an auto that you make, untick **Reset Odometry** (see [Autonomous](#autonomous-and-the-swerve-test-suite)) | The robot drives straight |
| SysId and gain tuning | Feedforward and PID gains mean nothing until the hardware and frame are right | Step 6 above works |
| [Live tuning](#live-tuning) | It ships OFF, so the robot runs exactly the gains in the deployed code, and turning it on later needs no redeploy | You sit down to tune gains, and want to edit them from the dashboard |

Everything you eventually have to do is in the
[First-setup checklist](#first-setup-checklist) at the bottom of this file.

---

## The Hardware block and AUTO

`Constants.Hardware` names what is bolted on, one line per choice:

| Constant | Ships as | Choices |
|---|---|---|
| `DRIVE_MOTOR` | `KRAKEN_X60` | `KRAKEN_X60`, `KRAKEN_X44`, `FALCON_500`, `NEO`, `NEO_2` |
| `STEER_MOTOR` | `AUTO` (the module's usual steer motor for the drive motor) | `AUTO`, or any motor above that the module holds, in the drive motor's family |
| `SWERVE_MODULE` | `SDS_MK4I` | `SDS_MK4I`, `SDS_MK4N`, `SDS_MK5N`, `SDS_MK5I`, `WCP_SWERVE_X`, `WCP_SWERVE_X_FLIPPED`, `WCP_SWERVE_X2`, `WCP_SWERVE_XS`, `WCP_SWERVE_X2S`, `THRIFTY`, `CUSTOM` |
| `MODULE_RATIO` | `L3_PLUS` | `L1`, `L2`, `L3`, `L1_PLUS`, `L2_PLUS`, `L3_PLUS`, `R1`, `R2`, `R3`, `CUSTOM` |
| `ABS_ENCODER` | `AUTO` (the module's usual encoder) | `CANCODER` |
| `GYRO` | `PIGEON2` | `PIGEON2`, or `NONE` (the heading comes from the wheels and drifts; the boot check warns) |
| `MECHANISM_MOTOR` | `KRAKEN_X60` | the motors above; each mechanism's `MOTOR` line starts from it and can name its own |
| `VISION` | `LIMELIGHT` | `LIMELIGHT`, `PHOTONVISION`, `NONE` |
| `LEDS` | `CANDLE` | `CANDLE`, or `NONE` for a robot without one |
| `POWER` | `NONE` | `NONE` |
| `GAME_PIECE_SENSOR` | `NONE` | `NONE` |
| `CANIVORE_NAME` | `""` (the roboRIO's CAN bus) | the CANivore's name |
| `PHOENIX_PRO` | `false` | `true` when your TalonFXs are licensed: FOC and the fused CANcoder |

**Some modules need numbers from you.** The template only fills in a number that the
maker has published and that we could confirm:

| `SWERVE_MODULE` | What you type in `SwerveConstants` |
|---|---|
| `SDS_MK4I`, `SDS_MK4N`, `SDS_MK5N` | Nothing: the ratios and the wheel size are filled in |
| `SDS_MK5I` | `TURN_GEAR_RATIO` |
| `WCP_SWERVE_X`, `WCP_SWERVE_X_FLIPPED`, `WCP_SWERVE_X2`, `WCP_SWERVE_XS`, `WCP_SWERVE_X2S`, `THRIFTY` | `MODULE_RATIO = CUSTOM`, then `DRIVE_GEAR_RATIO`, `TURN_GEAR_RATIO`, and `WHEEL_DIAMETER_METERS` |
| `CUSTOM` | The same three, and `Hardware.ABS_ENCODER` |

If one is missing, the robot code stops at boot and names the field. The numbers are
on the maker's product page for your module and gear set.

The catalogs also list hardware that this release cannot drive yet: the NEO
Vortex (SPARK Flex), the SPARK data-port absolute encoder (and so the REV
MAXSwerve), the ADIS16470, ADIS16448, and navX gyros, addressable LEDs, the PDH
and PDP power readings, and the beam-break and CANrange game-piece sensors.
Choosing one stops the robot code at boot with a message that says what to use
for now. Nothing fails quietly.

**AUTO.** A number set to `AUTO` in `Constants.java` is worked out from the
Hardware block: the drive and steer gear ratios, the wheel diameter, the top
speed, the robot MOI (a box estimate from the mass and bumpers), the odometry rate
(100 Hz on the roboRIO's bus, 250 Hz on a CANivore), and the current limits of the
swerve and every mechanism (from the fitted motor). Type a number over `AUTO` and
the typed number wins. Code never reads an `AUTO` field directly; it reads
`frc.robot.hardware.Resolved`, which applies that rule, and a test fails if
anything reads around it.

**What never derives.** A kV is a measurement, so `DRIVE_kV` and each mechanism's
`kV` stay typed; the boot report prints the datasheet seed beside it as
information. A cruise speed and an acceleration are choices, so they stay typed;
the report prints the free speed beside the cruise and warns when the cruise is
above it. The CAN IDs, the frame, the mass, and the gains are yours to type.

**The boot check.** Before anything is built, the robot checks the selection:

- **Errors** stop the robot code, with every problem and the field to change
  listed at once in the Driver Station console. A motor the module cannot hold, a
  `CUSTOM` ratio with no number typed, a hardware choice this release cannot
  drive yet, a typed current limit above the motor's ceiling, or a typed top speed
  above the free speed are all errors.
- **Warnings** print and raise a dashboard alert, and the robot runs: a typed
  ratio more than 5% from the catalog's, a `DRIVE_kV`, `TurretConstants.kV`, or
  `ShooterConstants.kV` more than 15% from the motor's datasheet number,
  `GYRO = NONE`, a cruise above the free speed, or the MOI still being the box estimate.
- **Notes** print once: a value that came from a default you should know about,
  like the nominal wheel diameter.

The whole selection and every resolved value, each with its source, are also
recorded as log metadata under `Hardware/`, so a log names the hardware that
produced it.

**PathPlanner.** The robot builds PathPlanner's `RobotConfig` in code from the
resolved values, so a motor or module swap reaches the path follower with no GUI
edit. The build (`syncPathPlannerSettings`, run before `test` and every deploy)
writes the same numbers into `deploy/pathplanner/settings.json` for the GUI's
previews, and `PathPlannerSettingsSyncTest` checks that the two agree.

**After a swap.** Change the line, build, deploy, and read the boot report. After
a change of motor family (TalonFX to SPARK or back), the swerve refuses to drive
until its motor directions are measured again (one minute in Test mode; if you had pasted
them into `SwerveConstants`, also paste the new lines and deploy), and
every mechanism's direction should be checked by hand (step 6 of
[the first hour](#the-first-hour-on-a-real-robot)), because the
template does not yet know whether the two vendors spin the same way for the same
setting. Re-run SysId for the drive `kV`.

---

## Swerve calibration

Each swerve module needs an **encoder offset** (where its wheel points when the
code calls it straight ahead) and **two motor directions** (drive and steer). A
wrong steer direction turns the steer loop into positive feedback and spins the
wheel, so the template never guesses: on a real robot, if any module is missing
any of the three, **all four modules refuse to drive** and a dashboard alert names
the module and the missing value. The simulator does not need a calibration.

### Running it

1. Put the robot on the floor, with room to push it 0.3 m forward. (Turning the wheels by
   hand is easier on blocks; then lower the robot to the floor before the push.)
2. On the Driver Station select **Test**, and leave the robot **disabled**. The
   routine refuses to run while enabled or with an FMS attached.
3. Press **Next** by setting the boolean `/SwerveCalibration/Next` to `true`. In
   Elastic, the **Setup** tab has the prompt and a Next and a Cancel button; Glass and
   OutlineViewer can set the topic too. The robot sets it back to `false` each time it reads it.
   `/SwerveCalibration/Cancel` stops the routine and stores nothing.
4. Follow the prompts. Each one prints in the Driver Station console and is
   published at `AdvantageKit/RealOutputs/SwerveCalibration/Prompt`:
   1. Point all four wheels straight forward (bevel gears to the robot's left),
      then Next. This measures the offsets.
   2. Turn **one wheel at a time** by hand, the one the prompt names, about a
      quarter turn counterclockwise, seen from above, then Next. Four times. This
      measures the steer directions, and finds swapped CANcoder and steer motor IDs.
      Swapped drive motor IDs need the check below.
   3. Point all four wheels straight forward again, then Next.
   4. Push the robot forward about 0.3 m in a straight line, then Next. This
      measures the drive directions.

The modules coast while the routine runs, so the wheels turn by hand. When it
finishes, the robot writes the result to
`/home/lvuser/calibration/swerve-offsets.json`, applies it, and may drive. **Numbers that are typed in
`SwerveConstants` count before the new ones.** The robot then says that the new calibration is not in
use, also after a restart, as long as the two differ: paste the lines that it printed over the typed ones, and deploy.

**Check the drive motor IDs.** With the robot on blocks and **disabled**, roll one wheel
forward by hand, and look at `Swerve/Module0/DrivePositionRad` to `Module3` in
AdvantageScope (0 = front left, 1 = front right, 2 = back left, 3 = back right). Only the
number of that wheel may change. Do this for all four. The calibration cannot see two swapped drive motors, and the
robot would then turn badly while it drives.

**Before it drives on the floor**, put the robot on blocks, enable teleop, and push
the stick forward a little. All four wheels must point forward and roll forward. The
routine cannot see every mistake: a robot that was pushed backward looks the same to
it as one with four motors the other way around.

### Keeping the numbers

The file lives on the roboRIO, so a reimaged or swapped roboRIO loses it. The
routine also prints one **paste-ready line per module**, for example:

```java
public static final ModuleConfig FRONT_LEFT = new ModuleConfig(2, 3, 4, 0.1234, false, true, "TALONFX");
```

Paste each line over the whole matching line, `FRONT_LEFT` through `BACK_RIGHT`, in
`SwerveConstants` before an event. A typed value always wins over the file. The
last field names the motor family the directions were measured with, so they
apply only while that family is fitted.

### What it checks

- A module whose absolute encoder counted down during the counterclockwise turn,
  or that moved less than 0.05 of a turn in a step, stores nothing, and the robot
  says which module and why. When other modules were measured, the numbers that an earlier run
  stored for this one are gone too, so the robot does not drive unless they are typed in
  `SwerveConstants`. Run the routine again.
- So does a module whose wheel was more than 10 degrees from straight while the robot
  was pushed, whose steer motor turned 20% more or less than its encoder (a wrong
  gear ratio), or whose wheel was turned while another wheel's encoder moved (swapped
  CANcoder or steer motor IDs).
- **Every start of the robot code:** each device must accept its settings, and a SPARK
  module must know its steering angle from the CANcoder. If one does not, no wheel
  drives, an alert names the module and the device, and the robot tries again while it
  is disabled.
- A measured steer direction that differs from the module's usual one, or four
  drive directions that are neither all the same nor left-and-right opposite,
  raise a warning alert. They usually mean a wheel was pointed the wrong way.
- A file that cannot be read is treated as missing, never as zeros.

---

## Test mode

Test mode, selected on the Driver Station, does three things in this template:

| What | Robot state | How |
|---|---|---|
| **Swerve calibration** | Test, **disabled**, no FMS | `/SwerveCalibration/Next` (above) |
| **Drive SysId** | Test, enabled | Driver, **hold**: Back + Y / Back + X (dynamic forward / reverse), Start + Y / Start + X (quasistatic) |
| **Elevator SysId** (the mechanism example) | Test, enabled | Operator, **hold**: the same buttons |

> **SysId drives the robot by itself.** Keep 5 m clear in front of it and behind it,
> and keep people away. It runs only **while you hold both buttons**: let go of either
> one, disable, or change the mode, and it stops. It also stops by itself after 4
> seconds, 3 m of driving, or 15 inches of elevator travel. Let go of the buttons
> before each new run, also before you change the direction. The limits are the `SYSID_` numbers in `SwerveConstants` and
> `ElevatorConstants`.

Entering Test enabled cancels every command and puts the state machine in `TEST`.
No mechanism moves: each one is held where it is, so a raised elevator does not
sink. Motors hold with force, so keep hands away all the same. The swerve SysId refuses to run on an uncalibrated
drivetrain. The Elastic layout switches to its **Testing** tab.

---

## Placeholders and your team number

The project ships as `0000-XXXX-Robot-Template`, where `0000` stands for a team
number and `XXXX` for a robot or season name. Those characters appear in **two
files**, plus the folder name:

| Where | It says now | Change it to | Does it break anything? |
|---|---|---|---|
| [`.wpilib/wpilib_preferences.json`](.wpilib/wpilib_preferences.json) | `"teamNumber": 0` | your team number | **Yes.** `./gradlew deploy` cannot find a roboRIO without it, and the build stops with that message instead of a network timeout |
| [`Robot.java`](src/main/java/frc/robot/Robot.java), the `ProjectName` metadata | `"0000-XXXX-Robot-Template"` | your project name | No. It is a label stored in every log file |
| The folder itself | `0000-XXXX-Robot-Template` | for example `<team>-2026-Robot` | No. Nothing in the build reads the folder name |

There is no second copy of the team number anywhere. `build.gradle` reads it from
`wpilib_preferences.json` (`project.frc.getTeamNumber()`), and the WPILib VS Code
extension writes to that same file when you use **Set Team Number** from the
command palette. To check you got them all:

```bash
grep -rn -I "0000-XXXX" --exclude-dir=build --exclude-dir=bin --exclude-dir=.git --exclude-dir=.gradle --exclude-dir=.claude .
grep -n teamNumber .wpilib/wpilib_preferences.json
```

In Windows PowerShell:

```powershell
Get-ChildItem -Recurse -File src, .wpilib | Select-String "0000-XXXX"
Select-String teamNumber .wpilib/wpilib_preferences.json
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
| **Drivetrain** | AdvantageKit-native swerve (GyroIO + ModuleIO), closed-loop velocity, alliance-aware field drive, X-lock, SysId, PathPlanner pathfinding, all replayable |
| **Hardware** | One `Hardware` block picks every IO; ratios, speeds, current limits, and the PathPlanner model are derived (`AUTO`), and a typed number wins; a boot check refuses an impossible selection with the full list of fixes |
| **Swerve calibration** | Encoder offsets and motor directions measured in Test mode, stored on the roboRIO, printed as paste-ready lines; the drivetrain refuses to drive without them |
| **Architecture** | A `Superstructure` state machine drives every mechanism; controllers are polled, not bound to commands |
| **Replay** | Full AdvantageKit **deterministic replay** via an IO layer in every subsystem, drivetrain included (REAL, SIM, and REPLAY modes) |
| **Autonomous** | PathPlanner **and** Choreo in one chooser; named commands; on-the-fly `AutoAlign`; a routine composer for events; a **swerve test suite** |
| **Dashboard** | Elastic layout served from the robot; auto tab-switching; alerts; a Ready light |
| **Live tuning** | Gains, limits, and setpoints editable from a dashboard without a redeploy, off by default, locked out by the FMS |
| **Vision** | Limelight **or** PhotonVision pose fusion, chosen with one constant |
| **Shooting** | Shoot-on-the-move solver (turret, flywheel, and launch angle from pose, velocity, acceleration, and a 3D target); refuses to fire a shot it cannot make |
| **Not breaking things** | Current limits on every motor from the fitted motor, automatic intake jam clearing, and a boot seed that survives a code redeploy (it waits for the motor controller's first message, and says so if none comes) |
| **Sensors** | A documented reference catalog of every popular FRC sensor (none wired in by default) |
| **Simulation** | Physics sim for the drivetrain and every mechanism (runs inside each IO) |
| **Tests** | What the robot does with a button, a stick, a tag, or an error, the hardware catalogs and every combination of them, the boot check, swerve calibration, units, PathPlanner sync, the tuning contract, and more |
| **Mechanisms** | Elevator, arm, wrist, turret, shooter, intake, indexer, end effector, climber, and LEDs |

---

## Architecture

### State machine (no commands)

There are no button-to-command bindings. Instead:

- **Subsystems are plain actuator classes.** Each exposes setpoint setters, state
  getters, and a `periodic()`. They own motors only: no commands, no sensors.
- **The [`Superstructure`](src/main/java/frc/robot/Superstructure.java) is the
  brain.** The robot is always in one `SuperState` (START, IDLE, INTAKE, HOLD, AIM,
  SHOOT, SCORE_LOW/MID/HIGH, CLIMB_DEPLOY, CLIMB, EJECT, MANUAL, TEST); its
  `periodic()` applies SAFE DEFAULTS for every actuator first, then the current
  state overrides only what it names, so a state can never leave an actuator
  running at a previous state's command. **START** is the state after every enable:
  everything is held where it is until the first button, operator stick, or auto action.
- **Control is polling-based** in [`RobotContainer`](src/main/java/frc/robot/RobotContainer.java):
  teleop reads the controllers to drive the chassis and pick the state.

**The only command-based pieces** are the external tools that require it:
PathPlanner (autos, pathfinding) and SysId. The `CommandScheduler` runs each loop
solely for those; it never runs a mechanism.

### AdvantageKit IO layers and deterministic replay

Every mechanism is split into a small **IO layer** so its logic can be re-run
against a recorded log and reproduce the exact same behavior:

```
subsystems/arm/
  ArmIO.java          # interface + @AutoLog ArmIOInputs (everything read FROM hardware)
  ArmIOTalonFX.java   # TalonFX motors (Kraken, Falcon): talks to the TalonFX; advances the physics sim
  ArmIONeo.java       # SPARK MAX motors (NEO, NEO 2.0, NEO 550): same behavior; advances REV's SparkSim
  Arm.java            # subsystem: reads inputs, acts ONLY on them, applies setpoints
```

- `@AutoLog` generates `ArmIOInputsAutoLogged`, which serializes the inputs to the
  log and (in replay) reads them back.
- The subsystem's `periodic()` calls `io.updateInputs(inputs)`, then
  `Logger.processInputs(...)`, then makes all decisions from `inputs`, never from
  hardware directly. That is what makes replay deterministic.

**Which IO is built** is decided in one place,
[`hardware/Backends.java`](src/main/java/frc/robot/hardware/Backends.java), from
the Hardware block and the mode. `RobotContainer` passes the result straight to
each subsystem. The swerve gains are defined once in volts and wheel units, and
each IO converts them to its controller's native units, so one set of constants
serves both vendors; still re-verify with SysId after switching.

**Modes** ([`Constants.LoggingConstants.getMode()`](src/main/java/frc/robot/Constants.java)):

| Mode | When | IO used | Behavior |
|---|---|---|---|
| REAL | on the roboRIO | the TalonFX or SPARK IO each `MOTOR` line picks; the gyro `GYRO` picks | log inputs and outputs to disk and NT |
| SIM | on a laptop (`simulateJava`) | the same mechanism IOs (both vendors simulate); `ModuleIOSim` for the swerve | log to NT |
| REPLAY | re-run a log | a no-op IO | inputs come from the log; time is driven by the log |

Set `LoggingConstants.SIM_MODE = Mode.REPLAY`, then `./gradlew replayWatch` (or
open a `.wpilog` in AdvantageScope) to step through a match frame by frame.

**The drivetrain is AdvantageKit-native** (a `GyroIO` and four
`ModuleIO`s with a WPILib `SwerveDrivePoseEstimator`), so it replays
deterministically like every mechanism, with no CTRE `SwerveDrivetrain` black box.
Odometry runs on a high-frequency signal thread (`PhoenixOdometryThread`, at the
resolved `ODOMETRY_FREQUENCY_HZ`: 100 Hz on the roboRIO's bus, 250 Hz on a
CANivore) for TalonFX modules and the Pigeon 2, feeding every sample into the pose
estimator; SPARK modules and the simulator use one sample per 50 Hz loop.

---

## Project structure

```
src/main/java/frc/robot/
├── Main.java · Robot.java · RobotContainer.java
├── Superstructure.java     # the state machine that drives every mechanism
├── RobotState.java         # global pose/velocity snapshot (optional convenience)
├── Constants.java          # THE single constants file, the Hardware block at the top
├── Sensors.java            # sensor catalog + integration guide (reference only)
├── Dashboard.java · LimelightHelpers.java
├── hardware/               # the catalogs, AUTO, the boot check, and Backends
│   ├── Motor · Controller · SwerveModule · ModuleRatio · AbsEncoder · Gyro ...  # catalogs
│   ├── HardwareSelection.java  # what Constants.Hardware and the MOTOR lines name
│   ├── Derived.java · Resolved.java  # what AUTO works out to, and typed-wins
│   ├── HardwareValidation.java · HardwareStartup.java  # the boot check and report
│   ├── BackendChoice.java · Backends.java  # which IO class is built
│   ├── LiveRanges.java         # live tunable ranges that follow the motor
│   ├── PathPlannerSettingsWriter.java  # writes the derived settings.json keys
│   └── SwerveCalibration.java  # offsets, directions, the file, the routine
├── util/
│   ├── AimingCalculator.java  # shoot-on-the-move solver
│   ├── AllianceFlipUtil.java  # flip BLUE field positions to RED
│   ├── AutoAlign.java         # generic pathfind-to-pose
│   ├── DriveToPose.java       # terminal drive-to-pose P controller (AutoAlign's last step)
│   ├── LocalADStarAK.java     # AdvantageKit-compatible pathfinder
│   ├── LoggedTunableNumber.java · LoggedTunableBoolean.java
│   ├── TunableSpec.java       # one tunable's metadata (label, unit, range, safety)
│   ├── TuningManifest.java    # publishes the whole tunable surface (TUNING-PROTOCOL.md)
│   ├── TuningSwitch.java      # the runtime live-tuning switch (default OFF; FMS forces it off)
│   ├── BootSeed.java          # "is this a power cycle or a redeploy?" encoder-seed guard
│   ├── HomeSwitch.java        # limit switch at the start position: when may it set the zero?
│   ├── PhoenixUtil.java · SparkUtil.java  # config-retry helpers, the Pro license check
│   └── GeomUtil.java · EqualsUtil.java · Elastic.java
├── auto/                      # compose an autonomous routine at an event, no redeploy
└── subsystems/
    ├── swerve/{Swerve, GyroIO, GyroIOPigeon2, Module, ModuleIO, ModuleIOTalonFX, ModuleIONeo, ModuleIOSim, PhoenixOdometryThread}
    ├── elevator/ arm/ wrist/ turret/ shooter/ intake/ indexer/ endeffector/ climber/  # Xxx, XxxIO, XxxIOTalonFX, XxxIONeo
    ├── vision/{Vision, VisionIO, VisionIOLimelight, VisionIOPhoton}
    └── leds/LEDs.java         # CANdle, output-only
src/main/deploy/
├── elastic-layout.json        # served on port 5800
├── pathplanner/               # settings, navgrid, Example Auto + the "Swerve Tests" suite
└── choreo/Demo.traj
```

---

## What to change when something is wrong

The `TUNE` markers in `Constants.java` say *which numbers are tunable*. This says
*which one to reach for*, given a symptom you can see from the driver station.
Work down the table: the rows are roughly in the order a season needs them, and a
later row is not worth touching until the earlier ones are right.

Most rows can be changed **live, without a redeploy**: flip the **Live Tuning**
switch on the Elastic Testing tab, watch the matching readout in AdvantageScope
or Elastic, and when you are happy **paste the number into `Constants.java` and
switch live tuning back off**. The robot writes the list of changed values for you
at `/Tuning/_Snapshot`, naming the constant each number belongs in. The whole
workflow is [Live tuning](#live-tuning) below.

| What you see | Knob | Which way | Watch |
|---|---|---|---|
| The robot will not drive at all | the swerve calibration alert | run [Swerve calibration](#swerve-calibration) | `SwerveCalibration/DriveRefused` |
| Robot creeps or drifts when the sticks are centered | `OperatorConstants.TRANSLATION_DEADBAND` | Up, a little at a time (needs a redeploy) | `Swerve/ModuleStates` |
| Drives fine but odometry drifts over a match | `SwerveConstants.WHEEL_DIAMETER_METERS` | Drive a measured 3 m; scale by (real ÷ reported); needs a redeploy | `Swerve/OdometryOnlyPose` |
| Wheels fight each other / robot shudders | `SwerveConstants.TURN_kP`, then `TURN_kD` | kP down first, then kD up | `Swerve/ModuleStates` |
| Path following lags behind the path | `AutoConstants.TRANSLATION_kP` | Up, 1.0 at a time | `Draggables/ActivePath` vs `Swerve/Pose` |
| Path asks for more than the robot can do | `ROBOT_MASS_KG`, `ROBOT_MOI`, `DRIVE_CURRENT_LIMIT` | Make them the real values; the robot rebuilds its PathPlanner model from them | the boot report |
| An alert says that a mechanism is switched off | none: read the reason in the console | put it in its start position, and turn the whole robot off and on | the alert |
| Arm or elevator sags below its target | `kG` for that mechanism | Up until it holds still with `kP` at 0 | `Arm/TargetDeg` vs the measured angle |
| Arm or elevator oscillates around its target | `kD` up, or `kP` down | Change one at a time | the same pair |
| "At target" flickers true while still moving | `AT_TARGET_MAX_VELOCITY` | Down | the mechanism's velocity input |
| Mechanism moves in slow motion under MAXMotion (NEO) | `MAXMOTION_PROFILE_TOLERANCE` | **Up**, because it is a lag bound, not a deadband | applied volts |
| A mechanism gets hot or a gearbox strips | that mechanism's `STATOR_CURRENT_LIMIT` (TalonFX) or `SUPPLY_CURRENT_LIMIT` (SPARK; the stator one does nothing there) | Down | its `...SupplyCurrentAmps` value in the log, and the temperature where one is logged |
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
| The pose snaps to another place during a match (`Vision/SnapCount` goes up) | the odometry was wrong, or a camera's mounting numbers are | fix that, not `POSE_JUMP_BYPASS_SEC` | `Vision/PoseDisputed`, `Vision/RejectCounts` |
| The auto does not start, or stops on the way | the alert or the Driver Station message says how far the tags put the robot from the path | move the robot, pick the right auto, or check `FIELD_CHOICE` and the camera mounting | `Vision/PoseDisputed` |

---

## Live tuning

Gains, setpoints, limits, and speeds can be changed **from the dashboard, on a
robot that is switched on**, without a laptop, a rebuild, or a redeploy. It ships
**off**, and a team that never turns it on runs exactly the numbers in
`Constants.java`, every time. If that is you, skip this section; nothing here
happens by itself.

This part is written for the person turning the knob, who does not have to be the
person who writes Java. The machine-readable contract a dashboard is built
against is [`TUNING-PROTOCOL.md`](TUNING-PROTOCOL.md) (`frc-tuning/1.1`).

### Turning it on

| | |
|---|---|
| **Where** | The **Testing** tab of the shipped Elastic layout: a **Live Tuning** switch, a **Tuning Live** light beside it that says whether the robot agrees, and **Values Changed**, a count of how many numbers are no longer what the code says |
| **What that switch writes** | The boolean topic `/Tuning/_Control/Enable`. If you do not use Elastic, edit the same topic in Glass or OutlineViewer |
| **How you know it took** | The **Tuning Live** light turns orange (it is green when tuning is off, because off is the state you want to be in) and the driver station prints `[Tuning] Live tuning is ON`. If it did not take, the message names the lockout that stopped it |
| **How long it lasts** | Through a redeploy, so a tuning session does not mean flipping it back on ten times an afternoon. **Not** through a power cycle: a robot that has been switched off and on again is running exactly the code that was deployed to it |
| **On a field** | It cannot be turned on. Attaching an FMS forces the switch off, erases the request, and holds it there for the whole match. When the FMS lets go the switch is still off, and turning it back on is a thing a person does on purpose |

There is no step to add and no file to create. The switch exists on every build
unless somebody sets `LoggingConstants.TUNING_AVAILABLE = false`, which removes
live tuning from the deployed code entirely and is the right answer for a
competition build if you want that guarantee written down rather than remembered.

### What you can change

Everything a team adjusts at an event: gains, feedforwards, preset
positions, speeds, tolerances, debounce times, current limits, and soft limits. In
[`Constants.java`](src/main/java/frc/robot/Constants.java) each one carries a
`LIVE` marker. On the robot each one is a NetworkTables topic under `/Tuning/`,
named after the mechanism that owns it: `/Tuning/Shooter/kP`,
`/Tuning/Arm/MaxVelocity`, and so on.

Each value is published with a plain name ("Shooter P gain"), its unit, the range
the robot will accept, and one line of English describing what it does and which
way to move it. It also carries a group named after **what the robot is doing**:
`Driving`, `Picking up game pieces`, `Reaching and placing`, `Shooting`,
`Climbing`, `Seeing the field`, and `Lights`. A dashboard that reads
`/Tuning/_Manifest` builds its whole panel out of that. Defaults and some ranges
follow the Hardware block (a NEO gets a lower current-limit ceiling than a Kraken),
so the panel always matches the robot in front of you.

What is **not** tunable: gear ratios, wheel sizes, CAN IDs, motor directions,
encoder offsets, and frame dimensions. Those describe what the robot *is*, and are
marked `FIXED`. Changing one from a dashboard makes the code stop matching the
robot, with nothing in source control to say why.

### What is safe to change while the robot is moving

| Kind of number | Examples | What happens if you change it while enabled |
|---|---|---|
| Gains, feedforwards, speeds, tolerances, trims | `Shooter/kP`, `Arm/MaxVelocity`, `Shooter/TrimRps`, `Intake/StallCurrent` | **Applied at once**, to a mechanism that may be moving. This is the point of live tuning |
| Preset positions, current limits, and soft limits | `Elevator/StowedHeight`, `Arm/StatorCurrentLimit`, `Turret/MaxAngle` | **Held, not applied.** The robot takes it at the next disable, and a new preset counts from the next time a button or an auto sends the mechanism there |

Every number is **clamped to its range on the robot**, so a slider dragged to the
end, a units mix-up, or a client with a bug cannot reach a mechanism with a wild
value.

**Stand clear while you tune an enabled robot.** Typing a number does not start a
mechanism that stands still, but one that is already running or holding a position
uses the new number within 20 ms: a roller changes speed, and an arm with a new gain
can jump.

### Keeping a number you found

A live edit lives in the robot's memory and is **gone at the next reboot**. To
keep one:

1. Tune until you like it. Watch `/Tuning/_Applied/<name>`, which is what the
   robot is really using, not the box you typed in.
2. Read **`/Tuning/_Snapshot`**: a plain-text list of every value that differs
   from the deployed code, naming the constant each one belongs in. Open it in
   Glass or AdvantageScope (it is a multi-line string, which is why it is not on
   the Elastic layout). It is written into the match log as well.
3. Paste each number into the constant the snapshot names, in `Constants.java`.
4. Turn the switch off, `./gradlew test`, deploy.

Until you do step 3, the robot is running something the code does not say. It
tells you so: the driver station names each value as it moves, `Values Changed`
counts them, and an alert stays up while the count is above zero, **including
after tuning has been switched back off and including on the field**.

### The three constants

In `LoggingConstants`. You almost certainly want all three left alone.

| Constant | Ships | What it does |
|---|---|---|
| `TUNING_AVAILABLE` | `true` | `false` removes live tuning from the build. No control topic is published, so there is nothing on the network for anything to write to |
| `TUNING_MODE` | `false` | Where the runtime switch starts on a freshly powered robot |
| `TUNING_SURVIVES_POWER_CYCLE` | `false` | `true` makes the switch outlive a power cycle. For a long bench session on one mechanism, and nothing else |

---

## Example mechanisms

Every powered mechanism is a package with an IO interface, a TalonFX IO, a SPARK
IO, and the subsystem (`XxxIO`, `XxxIOTalonFX`, `XxxIONeo`, `Xxx`). Its motor is
its `MOTOR` line in `Constants.java`, which starts from
`Hardware.MECHANISM_MOTOR`. Each is a self-contained example of a different
control pattern, so copy the closest one:

| Mechanism | Pattern it teaches |
|---|---|
| **Elevator** | Linear position (inches); dual-motor **follower**; Motion Magic + static gravity; `ElevatorSim` |
| **Arm** | Rotational position (degrees); Motion Magic; **cosine gravity**; `SingleJointedArmSim` |
| **Wrist** | The end-effector pitch joint, a second rotational-position copy (arm and wrist coordination) |
| **Turret** | Limited-travel aiming; `PositionVoltage`; chassis-omega feedforward; `DCMotorSim` |
| **Shooter** | Closed-loop **velocity**; kV/kS feedforward; one-sided, both-edges-debounced "at speed" gate; `FlywheelSim` |
| **Intake** | Combined Motion Magic pivot + open-loop roller, with automatic jam detection and a reverse burst. The pivot and roller motors must be the same family |
| **Indexer** | Open-loop conveyor roller |
| **End Effector** | Roller claw or gripper: grab, hold, release |
| **Climber** | Position in mechanism rotations; brake mode; soft limits |
| **LEDs** | CANdle, state-driven; output-only (no IO layer) |

The shipped elevator cruise (20 in/s) is under the free speed of the shipped
Kraken X60 elevator (24.44 in/s). If you type a cruise above your elevator's free
speed, the boot check warns about it.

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

Each entry says exactly **what to change** (channel or CAN ID, polarity, scale,
vendordep) and, for deterministic replay, how to log the reading through an IO
`@AutoLog` inputs struct. The general recipe (add to an IO, expose a getter, use it
in a Superstructure transition, wire "has piece" into the LEDs) is at the top of
the file.

---

## Shoot-on-the-move

[`util/AimingCalculator.java`](src/main/java/frc/robot/util/AimingCalculator.java)
turns the robot's **pose, field velocity, field acceleration**, and a **3D target**
(x, y, height) into the turret angle, flywheel speed, and launch angle that hit the
target **while the robot is moving**. It iteratively solves for a "virtual target"
that leads the shot by the release velocity times the projectile's flight time,
including the tangential velocity chassis rotation adds at an off-center launcher.
Distance to flywheel speed, launch angle, and flight time come from lookup tables
you fill from test shots (`ShooterConstants`). The math is game-agnostic; the
target position is an input. The `AIM` and `SHOOT` states feed it live drivetrain
data and apply the result to the turret and flywheels.

**On target while moving.** `Turret/AtTarget` compares the turret's speed with how
fast the aim itself moves, so driving past the target does not block the shot. The
turret is also told how fast the aim moves, through `TurretConstants.kV`. Without it the
turret stays too far behind, and `SHOOT` holds the piece. It ships as 2.4, the number for
a Kraken at 20:1. For another motor or ratio, type the one from the boot report, and
change `kP` by the same factor; a warning at boot says so when `kV` does not fit. This was
tested with a simulated turret **without friction**, and up to 40 degrees per second. When
the aim moves faster than that, `SHOOT` may hold the piece until it is slower. A real
turret has friction, so tune yours in this order. First stand still: raise `kP` until the
turret stops within `ALLOWED_ERROR` of every aim. `kS` and `kV` hardly help there: both
follow the speed of the aim, and `kS` reaches its full size at 2 degrees per second. Then
tune `kS` and `kV` until `Turret/AtTarget` stays true while you drive past a target. When
you raise `kS`, stop before `Turret/AtTarget` starts to flicker.

**It refuses shots it cannot make.** `SHOOT` feeds a piece only when the flywheel
is at speed, the turret is on target, the turret aim was **not clamped** to a
travel limit, and the distance is **inside** the lookup tables' rows. Each of the
four conditions is logged, so "why won't it shoot" is answerable from the match
log.

---

## Vision: Limelight or PhotonVision

Both backends live in `subsystems/vision`. Pick one with a single constant:

```java
// Constants.Hardware
public static final VisionBackend VISION = VisionBackend.LIMELIGHT; // or PHOTONVISION, or NONE
```

`Backends` builds `VisionIOLimelight` or `VisionIOPhoton` accordingly; fill in
the matching config in `VisionConstants`. Both produce logged, replayable pose
observations that `Vision` fuses into odometry with a shared distance and
tag-count trust model.

**Set up the camera too.** The code cannot do this part.

- **PhotonVision:** name the camera as in `PHOTON_CAMERA_NAMES` (`front`). Give it an AprilTag
  pipeline, calibrate it at the resolution that the pipeline uses, turn on 3D mode and
  **Do Multi-Target Estimation**, and upload the field layout that matches
  `VisionConstants.FIELD_CHOICE` (welded or AndyMark).
- **Limelight:** name it `limelight-` plus the entry in `LIMELIGHT_NAMES` (`limelight-front`).
  Make pipeline 0 (`APRILTAG_PIPELINE`) an AprilTag pipeline, and upload the field map that
  matches `VisionConstants.FIELD_CHOICE`.

**Which way is a positive pitch?** For PhotonVision (WPILib's convention), a negative pitch
looks up: the shipped `Math.toRadians(-15)` is a camera tilted 15 degrees up. For a Limelight the
sign is the camera's own, and so is the sign of the side value: Limelight's pages disagree about it,
and this template has not checked either on a real camera. Whichever you
use, check the mounting numbers: place the robot at a measured spot where the camera sees tags,
keep it disabled, and compare the logged pose (`Swerve/Pose`) with where the robot stands. The flat
pose moves little when a pitch is wrong, so look at the height too. With PhotonVision, the logged
`Vision/ObservationHeightMeters` must be close to 0. It is also 0 in every loop without a new picture,
so look only where `Vision/HasObservation` is true. With a Limelight, look at the robot's height and
tilt in the camera's own 3D view. A pose within about 5 cm is normal. A steady error of 10 cm or more,
in the pose or in the height, means that a mounting number is wrong. When the camera is less than about
20 cm from the middle of the robot, a wrong pitch makes a smaller error. The robot's tilt in the
camera's own 3D view, which PhotonVision has too, shows it better.

**Every rejected frame is named and counted once** (`Vision/LastRejectReasons`, and per
camera `Vision/Camera0/Rejected/OUT_OF_BOUNDS`), so "vision is broken" becomes "camera 0 rejected 340
frames for OUT_OF_BOUNDS". The last gate, `POSE_JUMP`, is the only one that
compares a frame against where the robot already thinks it is: a single frame
should never teleport the robot.

**When the tags and the pose disagree.** One wrong frame is ignored. But when 10
frames in a row put the robot in the same other place, and no frame has agreed with
the pose for `POSE_JUMP_BYPASS_SEC` (2 seconds), the pose **snaps** to where the tags
are. While disabled it takes the heading from the tags too; in teleop only the
position, so the driver's "forward" never turns, with either backend. In autonomous the pose never snaps:
it moves slowly, or the auto stops (see
[Autonomous](#autonomous-and-the-swerve-test-suite)). `Driver/VisionReady` is false
while the tags disagree.

**Localizing while disabled (match setup).** So the drive team can place the robot
using the tags before the match, the estimated pose is driven by vision *while
disabled*: `VisionIOLimelight` reads **MegaTag1** (a full field solve including
heading) when disabled and **MegaTag2** (gyro-assisted, stable while driving) when
enabled, and `Vision` trusts the vision heading while disabled so the estimate
converges to the true field pose. While enabled the heading comes from the gyro only,
also with PhotonVision. A robot with `GYRO = NONE` therefore drifts during the match, and
the tags correct only its position.

**Field frame.** Every pose the robot logs or publishes is in WPILib's blue-corner
frame (origin at the blue alliance wall, right side), and the robot names it on
`/Kinetic/FieldFrame` (`wpilib-blue-corner`).

---

## Controls

Controllers are **polled** (no bindings). See the header of
[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java).

**Only a new press counts.** A button pressed while the robot was disabled or in
autonomous does nothing in teleop. One that is still held when teleop starts does
nothing until you let go and press it again. Only the sticks and the driver's A
(which stops the robot) work at once.

**Driver (0):** left and right stick = drive and rotate (scaled); A hold = X-lock
brake; left bumper = zero heading; (Test mode) hold Back/Start + X/Y = SysId.

**Operator (1):** A / B / Start = INTAKE / HOLD / IDLE (stow everything but the climber); Y / X / Back (hold) = AIM /
SHOOT / EJECT; D-pad down/left/up = SCORE_LOW / MID / HIGH, then **hold X to
release the piece** once the mechanisms arrive (one press of X either releases or shoots: let go
and press again for the other one); right/left bumper = climber
DEPLOY / CLIMB; left/right stick Y = MANUAL elevator / arm; (Test mode) hold
Back/Start + Y/X = elevator SysId.

**The newest choice wins.** A D-pad, A, B, Start, bumper, or stick that you use while X shoots ends
that press of X: the new choice stays, and X does nothing until you let go. **Even a light touch of
an operator stick starts MANUAL**, and that ends scoring: the elevator, arm, and wrist stop where they
are, and each stick moves only its own one. The turret turns to 0, and the intake retracts. X does nothing
in MANUAL, so the elevator does not come down by surprise. Press the D-pad again and then X to release the piece, or B and then
X to shoot. **A D-pad that you still hold** counts before Y, X, and Back. A, B, Start, a bumper, or a stick
ends it: it does nothing more until you let go or press another direction.

---

## Autonomous and the swerve test suite

PathPlanner and Choreo feed the **same** chooser (`SmartDashboard/Auto Mode`).
PathPlanner autos live in `deploy/pathplanner/autos`; drop Choreo `.traj` files in
`deploy/choreo` and they appear as **"Choreo: &lt;name&gt;"**. Named commands are
thin state-setters. The robot's PathPlanner model (mass, MOI, modules, top speed,
current limit) is built in code from `Constants.java`, and the build keeps
`settings.json` in step for the GUI. The `ScoreHigh` action only raises the elevator, arm, and wrist.
No action releases the piece at a scoring height, so write one of your own before you count on an
auto to score there.

**Compose one at an event, without a redeploy** (`frc-auto/1.0`). Alongside the
`.auto` files there is a third source: type an ordered list of steps into the
NetworkTables string `/Auto/Composer/Steps`, one step per line, and it becomes a
**Composed Routine** entry in the same chooser.

```
# Two piece, left side. Composed in the pit.
path: Example Path
action: Aim
action: Shoot
action: Wait(0.5)
```

A Choreo trajectory is `choreo: <name>`.

The robot publishes what it actually has to pick from (`/Auto/_Available/Paths`,
`/Auto/_Available/Choreo`, `/Auto/_Available/Actions`) and, in
`/Auto/_Composed/Report`, plain English about the routine it accepted or exactly
which line it could not use. A routine that does not validate runs **nothing**
rather than part of itself; nothing is accepted while the robot is enabled or
while an FMS is attached; every action parameter is clamped by the robot; and the
routine is saved on the roboRIO so it survives a power cycle. **The default is
off**: with nothing composed there is no extra chooser entry.
`AutoComposer.AVAILABLE = false` compiles the whole feature out for a competition
build.

**Preview before you enable.** Selecting an auto draws its whole path on the
Elastic field **while disabled**, so the drive team can sanity-check it before the
match. The poses are also logged under `Draggables/AutoPreview`.

**Start from vision, then course-correct.** The autos do not snap odometry to a
nominal start (`"resetOdom": false` in every `.auto`). Instead
`getAutonomousCommand()` seeds the start pose **only if vision has no recent fix**;
with a tag fix it keeps the vision pose and lets the holonomic controller drive the
**absolute** field path, so a slightly-off placement still finishes on target.
Without vision it falls back to the path's start pose, so shop testing still works.

**In every auto that you make, untick Reset Odometry.** PathPlanner ticks it in a new auto. It
would replace the pose, heading included, with the start of the path, and throw away what the tags
found, so a robot that was placed turned would drive off in another direction. The robot does not run
such an auto: while it is disabled, an alert says so and names the auto. Untick the box, save, and
deploy again. Without cameras, or with no tag in view, the robot takes the pose and heading of the
path start either way, so it must stand exactly there, facing that way.

**When an auto does not drive.** An auto that starts in the wrong place drives
somewhere nobody expects, so:

- If the tags put the robot more than 1 m (`AutoConstants.MAX_START_ERROR_METERS`)
  from the start of the path, the auto **does not run**. An alert says so while the
  robot is still disabled.
- If the tags put the robot up to 2 m (`VisionConstants.MAX_AUTO_CORRECTION_METERS`)
  beside its pose on the way, the pose moves to the tags **slowly** (0.5 m/s), and the
  robot goes back to its path without a jump.
- If they put it farther away than that, in 10 frames that agree and for at least
  0.3 s, the auto **stops**.
- If a step throws an error, the auto stops, the Driver Station shows the error, and
  teleop works as usual.
- If the auto's files cannot be read, if PathPlanner cannot build it, or if a path is so short
  that PathPlanner plans 0 s for it, the auto does not run, and an alert names it.
- **The paths of an auto must join**: each one starts where the one before it ends. If
  there is more than 1 m between them (the same number), the auto does not run, and an
  alert names the two paths. A composed routine then says `WILL NOT RUN`. PathPlanner
  does not warn you, and the robot would drive the gap in a straight line, whatever is
  in the way. Make them face the same way too, or the next path begins with a turn.
- The robot cannot check a path that follows an action that drives, or a path that may
  be cut short (in a race group, or beside the deadline of a deadline group). Look at
  those yourself. A named command that drives, or that sets the pose, must require the
  swerve, or the check takes it for one that does not move the robot. Such a command may
  stand **only between two paths**: not beside a path in a group, and not on an event marker.
  PathPlanner refuses that, and the auto does not run. The check does not look at what the
  commands on event markers do, so never set the pose there.
- **An action of your own** is one `registerAction("Name", "What it does.", () -> ...)` line in
  `registerNamedCommands()` in `RobotContainer`. PathPlanner and the composer then both know it by that
  name. To move a mechanism **during** a path, put such an action on an event marker. An action that
  drives is a step of its own between two paths.
- If something pushes the robot off its path, it goes back at no more than 1.5 m/s
  (`AutoConstants.MAX_PATH_CORRECTION_MPS`) on top of the speed of the path. It does not
  look for a way around anything.
- Enabling moves no mechanism, so an auto drives with the elevator and the arm where
  they were left. A raised robot can tip. If your robot needs it, **begin the routine
  with a stow action** (`Hold`, or `Idle` without a piece). An alert names every
  mechanism that is not stowed while the robot is disabled; it is a warning, and the
  auto still runs. The climber has its own alert, because `Hold` and `Idle` do not bring
  it in. With **nothing on its hook and nobody near it**, enable the robot and press
  `CLIMB` (the operator's left bumper), or turn the robot off and wind it in by hand.
- An auto that is stopped early also stops the mechanisms (the `IDLE` state): nothing
  spins, and the elevator and the arm move to their stowed position.
- Whenever nothing drives the robot any more (a path was interrupted, or ended while
  still moving), it stops within 60 ms.

If the robot **is** where it should be and the tags still disagree, a camera's mounting
numbers in `VisionConstants` are wrong. One camera with wrong numbers is enough to move
the pose, so check them before the first match.

**The "Swerve Tests" autos are a diagnostic suite.** Run each to isolate a
different failure and tune gains.

**Run them on an empty floor, never on a set-up field.** On the 2026 field most of them
lead straight into the HUB: the front of an 0.85 m robot meets it after about 1.6 m. The check
of the start place does not stop that, because the start is right in front of the HUB.

- Look along the way the robot faces: that is "forward" below. "Left" is its left at the start.
- Keep the room below free, and **at least 1.5 m more on every side**. These are the ways of the
  robot's center, and a robot that is not tuned yet misses them. Behind the end of
  **Accel Sprint** keep 4 m free.
- Without tags in view, the robot takes the place where it stands for the start, so any empty
  floor will do. If a camera sees field tags, the robot must stand within 1 m of the start on
  the field, so cover the camera or set `Hardware.VISION = VisionBackend.NONE`.

| Auto | Start (x, y) on blue, facing away from the blue wall (0°) | Room for the robot's center |
|---|---|---|
| **Straight 3m**, **Drive And Spin** | (2, 4) | 3 m forward |
| **Strafe 2m** | (2, 4) | 2 m to the left |
| **Rotate In Place** | (3, 4) | 0.5 m forward |
| **Square**, **Full Suite** | (2, 4) | 3 m forward and 3 m to the left |
| **Accel Sprint** | (2, 4) | 4 m forward, at up to 5 m/s |

What each one tells you:

| Auto | What it does | What a failure tells you |
|---|---|---|
| **Straight 3m** | drive +X 3 m, no rotation | ends off to a side: module offset, steer direction, or drift; overshoots the 3 m: translation `kP` |
| **Strafe 2m** | pure +Y strafe | curls or under/over-shoots: module direction or offset error |
| **Rotate In Place** | turn 270° counterclockwise while creeping 0.5 m forward, in about 3 s | overshoot or oscillation: rotation `kP`/`kD`; wrong amount: gyro |
| **Drive And Spin** | drive 3 m while spinning 360° | wobble or lag: holonomic controller gains, drive feedforward, or steer response |
| **Square** | 3 m square back to start | does not return to start: odometry error from wheel size, module positions, or gyro drift |
| **Accel Sprint** | 4 m at high acceleration | brownouts or cannot keep up: current limits, `kA`, wheel COF, or top speed |
| **Full Suite** | straight, strafe, rotate, square, with pauses, and a drive back to the start of the next one | a quick end-to-end sanity sweep, in just under 20 s |

Run **Straight 3m** and **Rotate In Place** first to dial translation and rotation
`kP` in `AutoConstants`, then **Square** to validate odometry, then the rest.

---

## AdvantageScope, Elastic, and replay

- **Elastic:** all publishing is centralized in `Dashboard.java`. Load the layout
  with **File > Download From Robot**, and again after an update that changes it. Choose
  **Overwrite**: with Merge, a widget that has no room is left out. Overwrite replaces your own
  changes on these four tabs. The robot serves
  `elastic-layout.json` from its deploy folder on **port 5800**. The robot
  switches tabs by mode (Setup, Autonomous, Teleop, Testing). The **Field** widget
  shows the live robot pose (vision-driven even while disabled), the selected
  auto's path (while disabled), and the path PathPlanner is following, autos and
  the obstacle-aware pathfinder (`AutoAlign`) alike, plus its target pose.
- **Health alerts and Ready:** motors, the gyro, swerve modules, and cameras that
  stop answering (each named), an uncalibrated swerve, latched brownouts,
  sustained CAN over 90%, loop overruns, an unknown alliance, missing controllers,
  hardware warnings from the boot check, and dirty-build deploys all raise WPILib
  Alerts. `Driver/Ready` and `Driver/VisionReady` give the drive team one staging
  light each, on the **Setup** tab, next to the auto chooser.
- **AdvantageScope:** every subsystem logs its IO inputs and outputs through
  AdvantageKit. On the robot the data streams over NetworkTables, and a `.wpilog` is
  written to a FAT32 USB stick in the roboRIO (`/U/logs`). Without a stick, or with a write-protected
  one, one that is too slow, or one with less than 50 MB free, **no log is saved**, and an alert says so. Connect
  AdvantageScope to the robot or open the log. Logs carry the git SHA, branch,
  dirty flag, build date, and the whole hardware selection as metadata.
- **Automatic output logging:** subsystem outputs are logged with AdvantageKit's
  `@AutoLogOutput` annotation on the getters (for example `Arm.getTargetDegrees()`
  and `Swerve.getPose()`), so they log and replay every loop automatically.
  `AutoLogOutputTest` asserts the whole annotated surface actually reaches the log.
- **`Draggables/` (AdvantageScope 3D):** one log table gathering every field-space
  pose worth dropping onto AdvantageScope's 3D or 2D field: `RobotPose` /
  `RobotPose3d`, the articulated `Components` (plus a `ZeroedComponents` reference)
  for the robot model, the alliance-flipped `AimTarget`, the selected auto's
  `AutoPreview`, and the live `ActivePath` / `TargetPose` from PathPlanner.
  Multi-select them and drag them onto the field at once.
- **Replay:** set `SIM_MODE = REPLAY`, point it at a `.wpilog` (or use
  `./gradlew replayWatch`), and the whole robot re-runs against the log with time
  driven by the log. Add an `@AutoLogOutput` getter (or a `Logger.recordOutput(...)`
  call) and it appears retroactively. A 2D `Mechanism2d` is also published for Glass.

---

## Simulation and tests

`./gradlew simulateJava` runs the full robot in the Sim GUI. Each mechanism's
physics advances **inside its hardware IO** (`updateInputs`), the TalonFX IOs via
`TalonFXSimState` and the SPARK IOs via REV's `SparkSim`, so the simulator honors
each `MOTOR` line and both vendor paths are exercised. Setting a `SuperState`
actually moves the mechanism; watch it in the `Mechanism2d`, the 3D view, or
AdvantageScope. The drivetrain runs on `ModuleIOSim` (a WPILib `DCMotorSim` per
module, built from the resolved motors), so the robot drives and its odometry
tracks in simulation.

`./gradlew test` (also run by `build`) runs every test. They keep passing when you
type in your own hardware: the ones that need exact numbers use a fixed robot
(`ReferenceRobot`), and the ones that need a path use paths of their own (`TestDeploy`). So you can
also delete the autos and paths that came with the template. A failure that names one of your
constants is about your robot. The simulated CTRE devices answer in real time, so on a busy computer a
test can fail although nothing is wrong: close other programs, and run it again. Use `./gradlew test` and not the
run buttons beside the tests in VS Code: those start in another folder, where some tests do not find the source files.
On GitHub, the job `other-hardware` runs only in the template itself, and is skipped in yours: it checks that these tests accept other hardware.
Among them:

- **`StaleButtonTest`**, **`SysIdHoldTest`**, **`NobodyDrivesTest`**,
  **`VisionPoseTest`**: the robot does not move when nobody asks it to.
- **`DrivingDirectionTest`**, **`SwerveOutputTest`**, **`SwerveDeviceTest`**,
  **`ShootingGateTest`**: stick directions on both alliances, wheel speeds, the gyro's
  sign, and the four conditions for a shot.
- **`ControllerRestartTest`**, **`BootSeedTest`**, **`BootSeedCallersTest`**,
  **`DashboardAlertsTest`**: what happens when a motor controller or the gyro loses power, or
  the code starts again, and that the drive team is told. `BootSeedTest` has one test for each
  row of the table in `BootSeed.java`.
- **`LateDriveReportTest`**: a drive that ends at the same pose, whether a drive motor reports
  its restart on time or late.
- **`ElevatorFollowerTest`**: the second motor of the elevator follows the first one, has no travel limits of its
  own, and with TalonFX motors counts the same way.
- **`HomeSwitchTest`**: a wire of a limit switch that breaks while the mechanism is raised
  does not set the zero.
- **`OwnNamesTest`**: finds most places where a copied mechanism still uses something of the original, such
  as its current limits, its CAN ID, or its name. Not all: see
  [Adding or removing a mechanism](#adding-or-removing-a-mechanism).
- **`StartAngleTest`**: a simulated arm, wrist, or intake that rests at its start angle
  reads that angle.
- **`MechanismListTest`**: every mechanism is stopped, held, and watched like the others.
- **`RobotContainerTest`**: the whole robot and state machine wire up and full
  loops run.
- **`HardwareComboMatrixTest`**, **`HardwareValidationTest`**, **`CatalogDataTest`**,
  **`DerivedValuesTest`**, **`OverrideRuleTest`**, **`LiveRangesTest`**: every
  catalog entry, every combination the boot check accepts or refuses, every AUTO
  derivation, the typed-wins rule, and the ranges that follow the motor.
- **`SwerveCalibrationTest`** and **`SwerveUnitTest`**: the calibration routine,
  the file, the refusal of all four modules, gain units, and setpoints.
- **`PathPlannerSettingsSyncTest`** and **`PathPlannerSettingsWriterTest`**: the
  in-code PathPlanner model and `settings.json` agree.
- **`TuningKeySnapshotTest`**, **`TunableSpecTest`**, **`TunableConstantPointerTest`**,
  **`LiveTuningContractTest`**: the `frc-tuning/1.1` keys and their metadata.
- **`FieldFrameTest`**: the robot publishes `/Kinetic/FieldFrame`.
- **`CanIdMapTest`**: every `*_ID` constant is unique and in range, with the
  offending field named on failure.
- **`ChoreoTrajectoryTest`**, **`AutoPreviewTest`**, **`ElevatorSimTest`**,
  **`AutoLogOutputTest`**, **`AimingCalculatorTest`**, **`ShotRefusalTest`**,
  **`GyroAlertTest`**.

A GitHub Actions workflow ([.github/workflows/build.yml](.github/workflows/build.yml))
runs `./gradlew build` on Windows and on Linux on every push and pull request, and in the
template itself also the tests with other sets of hardware. Tests fork one JVM per
class because simulated CAN devices reject duplicate IDs within a process.

---

## Kinetic

Kinetic is a driver station and tuning app. **Today it is for FTC teams; FRC support
is planned for Kinetic 2.x.** Use Elastic and AdvantageScope with this template now.
The robot already publishes what Kinetic is planned to read:

| What the robot publishes | What Kinetic 2.x is planned to do with it |
|---|---|
| `/Tuning/_Manifest` and the `/Tuning/` topics (`frc-tuning/1.1`, [`TUNING-PROTOCOL.md`](TUNING-PROTOCOL.md)) | Build a tuning panel from the code that is running, with plain names, units, safe ranges, and the FMS lockout |
| `/Auto/Composer/Steps` and `/Auto/_Available/` (`frc-auto/1.0`) | Compose an autonomous routine at an event from the paths and actions the robot has |
| `elastic-layout.json` on port 5800 | Load the robot's dashboard layout |
| `/Kinetic/FieldFrame` | Draw the robot's poses in the right field frame |
| `Sensors.java` and the `Superstructure` | Add sensors and mechanisms in the template's own shape |

Everything above works with Elastic, AdvantageScope, Glass, and OutlineViewer, and nothing in the
template needs Kinetic to run.

---

## Known limits

Version 1.0.2 is tested by its unit tests, which drive a simulated robot. **It has not
been tried on a real robot.** These depend on real hardware, so check them yourself
before you trust them:

- **Stopping.** SysId, the end of an auto, and an interrupted path stop the simulated
  robot. Try each one slowly, with room and with a hand on the disable key, first.
- **Snapping to the tags.** Tested with made-up camera frames, not with a camera.
- **Devices that answer late or refuse a setting.** The simulator cannot make a real
  motor controller do that. The refusal is tested with a fake one.
- **Motor controllers and gyros that restart.** The simulator cannot cut their power, so
  three things were never tried: the restart reports of real devices, a SPARK that gets
  its live tuning values again, and a SPARK steer motor that gets its angle again from the
  CANcoder. Check a SPARK swerve like this, before your first event. **Nobody touches a
  breaker, a wire, or a wheel while the robot is enabled.**
  1. Robot on blocks, wheels off the floor, robot **disabled**, all four wheels straight.
  2. Pull the breaker of **one steer motor**. Turn that wheel about 45 degrees by hand.
     Push the breaker in again. The console names the SPARK. If it names nothing, the
     restart report does not work on your robot: stop here, do not rely on this protection,
     and tell us.
  3. Everybody steps back. One person has a finger on Enter. Enable teleop, and push the
     stick forward a little.
  4. All four wheels must point the same way. If that one is about 45 degrees off, the
     SPARK did not get its angle back: disable, and do not drive until you know why. If it
     does not move at all, read the alert: it names a module without power.
  5. Disable, and do the same with the other three.

  A restart **while driving** is not part of this check. Do not try it by pulling breakers.
- **A drive motor that restarts and does not report it.** The robot finds a restart when
  the motor reports it, up to half a second late, or when the jump of its count is
  impossible. Without a report, a short dropout is enough for a possible jump: about 0.1 s
  after 1 m of driving, and 0.7 s after 6 m. The position on the field then moves by up to a
  quarter of the distance driven since the start, for each such motor, and no alert says so.
  Look at the robot on the field view after a brownout. Tags correct it, or set the pose again.
  Without a gyro, or while it does not answer, the heading turns too, by about 23 degrees
  after 1 m of driving and 137 after 6 m, so zero the heading after a brownout.
- **Only the roboRIO restarts.** The robot code keeps notes about where each mechanism was,
  so after a deploy it knows which ones it can trust. The roboRIO forgets the notes when it
  restarts itself, also that a mechanism had lost its zero. If you press its reset button,
  or restart it after an emergency stop, while the motors keep their power, a mechanism that
  reads neither its start position nor about 0 is switched off. **With a TalonFX, one that reads about 0 but is
  not in its start position gets a wrong zero**, and no alert says so. "About 0" is 2 degrees, 0.5 inches, or 0.1 climber turns, and with a TalonFX
  one turn of the motor more (18 degrees for a turret at 20:1), because a TalonFX does not
  always start to count at 0. With a SPARK, every mechanism that reads about 0 is switched off then, also an
  elevator that is down. Turn the whole robot off and on instead, with every mechanism
  in its start position. All the rules are in a table at the top of `util/BootSeed.java`.
- **What a SPARK says after it is turned on.** A mechanism with a SPARK gets its start position only when the
  SPARK reports that it was just turned on, and its position arrived without an error. Both come from REV's
  library and were never tried on a real SPARK. The robot code waits up to half a second for the
  report and as long again for the position, so the start can take about one second longer per mechanism, one after
  the other. If a mechanism stays off although you turned the whole robot off and on, read the reason in the
  console, and tell us.
- **A robot that is turned on with a mechanism away from its start position.** The motor
  controller counts from 0 wherever it stands, so it gets a wrong zero, and no alert says so,
  also not when only the roboRIO restarts after that.
- **The first deploy over 1.0.0 or older.** That code wrote no notes. Put every mechanism in its start
  position, and turn the robot off and on after that deploy, before you enable.
- **A motor controller that loses power while no robot code runs**, for example during a
  deploy. The mechanism is switched off when it stood away from 0 and then reads about 0. If it
  stood within about 6 degrees, 1.5 inches, or 0.3 climber turns of 0 (with a TalonFX one turn
  of the motor more), or somebody moves it far away before the code runs again, nobody notices.
  Turn the robot off and on when a motor controller lost power during a deploy.
- **A motor controller that loses power for less than about a second while the code runs.** When its
  mechanism stood near 0 and reads about 0 again, it keeps working, because a dip of the battery
  looks the same. If somebody moved it in that second, its zero is wrong, and nothing says so. The same is
  true when the robot code itself stood still while the controller had no power. After a longer gap it is
  switched off when the controller reports a restart within 5 seconds after it.
- **A mechanism that is switched off after a loose CAN wire.** When a motor controller
  was gone for a moment and the mechanism is more than a quarter of its travel away
  afterward, the robot cannot tell a real movement from a lost zero, so it switches the
  mechanism off. Put it in its start position, and turn the robot off and on. One wrong
  reading while the wire is fine is different: when the next one is right again, in a normal
  loop, the mechanism works again by itself. After a loop of 30 ms or more it stays off, and
  needs its start position and a new start of the robot too.
- **A very fast mechanism in a very slow loop.** When a mechanism stands far from 0 and
  is read at almost exactly 0 one slow loop later (60 to 200 ms), that looks like a lost
  zero, and it is switched off. In the simulation this happened to a turret, in up to 2 of
  100 swings with a slow loop at the start. The fix is the same.
- **A robot that is pushed while its gyro is gone.** If the gyro comes back near 0 and
  more than 20 degrees from what the wheels say, the robot takes that for a restart, and
  keeps "forward" where the wheels put it. Press the left bumper if it is wrong.
- **A heading that is set while the gyro is gone.** It stays when the gyro comes back, and only
  the wheels have counted since it was set. They slip, and they do not notice when somebody
  turns the robot by hand while it is disabled, so "forward" can be far off. The gyro cannot
  correct that, because it does not know how much of its turn came before the heading was
  set. A warning says so. Check that forward is still forward. If it
  is not, point the robot away from the driver and press the left bumper.
- **Loop time.** The overrun alert measures everything that the robot code does in a loop,
  but not the writing of the log. `LoggedRobot/FullCycleMS` in the log has both.
- **How far the robot rolls after an auto was stopped.** The simulated numbers are next to
  `MAX_AUTO_CORRECTION_METERS`. Real wheels on real carpet brake differently.
- **Test mode while disabled.** The calibration routine runs when the Driver
  Station is in Test and the robot is disabled. It relies on the Driver Station
  reporting Test while disabled; if the prompt says to select Test mode when you
  already have, tell us.
- **Enabling during calibration.** Enabling stops the routine and stores nothing;
  the modules stay refused until the next disable. Disable, and run it again.
- **An elevator with SPARKs and `FOLLOWER_OPPOSES_LEADER = true`.** Which way the count of such a follower goes on a
  real robot was never tried. If the code has it the wrong way around, the elevator stops with the
  alert about its two sides soon after it starts to rise. Check it by hand, before you enable the
  robot for the first time: robot **disabled** and elevator down, lift the carriage about 1 inch by
  hand and hold it. In the log, `Elevator/PositionInches` and `Elevator/FollowerPositionInches` must
  both rise by about 1. If the first one falls, or both, change `LEADER_INVERTED`. If only the second one
  falls, change `FOLLOWER_OPPOSES_LEADER`. Test again after each change, and with TalonFX motors too. With SPARKs, two
  rising numbers do not prove the direction: also look which way each motor shaft must turn to raise the
  carriage. `FOLLOWER_OPPOSES_LEADER` must be `true` when they turn opposite ways, and `false` when they turn the
  same way. If both constants fit how the motors are mounted, and a number still falls, do not use the elevator, and
  tell us.
- **The second motor of the elevator loses power for a moment while the elevator is raised.** It then
  counts from 0 up there, so the elevator stops, and it stops again after every enable, although the
  first motor knows the height. An alert says so. Disable the robot. Two people hold the carriage and lower it,
  and keep their hands out of the frame and the belt. With the power on, it moves slowly, because the motors
  brake; with the power off, it can fall. When it is down, turn the whole robot off and on.
- **Motor directions across vendors.** Whether a TalonFX and a SPARK spin the same
  way for the same setting is not confirmed. The swerve re-measures after a family
  swap; for the mechanisms, check each one's direction by hand after changing its
  `MOTOR` line (step 6 of [the first hour](#the-first-hour-on-a-real-robot)).
- **The steer cross-check.** The warning that a measured steer direction differs
  from the module's usual one is based on CTRE's convention, and may warn on a
  SPARK steer motor that is set correctly.
- **One CAN bus for every CTRE device.** `CANIVORE_NAME` puts every TalonFX,
  CANcoder, Pigeon 2, and the CANdle on that CANivore, mechanisms included. A robot with
  mechanism TalonFXs on the roboRIO's bus and the drivetrain on a CANivore is not
  supported yet: those mechanisms report "not responding".
- **The gyro and odometry rates.** The Pigeon 2 and TalonFX odometry run at 100 Hz
  on the roboRIO's bus and 250 Hz on a CANivore. With SPARK modules both run at the 50 Hz of the
  loop, and each loop uses the newest gyro sample. By calculation, that heading can be up to about
  0.04 seconds old.
- **NEO 2.0.** WPILib 2026 has no NEO 2.0 model, so the template uses WPILib
  2027's numbers for it.
- **A boot error stops the robot code.** That is on purpose: the Driver Station
  console lists every problem with the field to change, and the robot code
  restarts until the selection is fixed.

---

## Planned next

- **roboRIO gyro choices:** the ADIS16470, the ADIS16448, and the navX (with
  Studica's library).
- **Tank drive and the KitBot:** a tank drivetrain beside the swerve, and a
  preset for the Kit of Parts drive base.
- **Presets:** one-time starting points for the Hardware block by budget and by
  chassis.
- **The test bench:** run one motor at a time, under a low output cap, from the
  dashboard in Test mode.
- **The controller swap:** run the whole robot from one controller or two,
  chosen on the dashboard.
- The hardware the catalogs list but this release refuses (SPARK Flex, the SPARK
  data-port encoder and REV MAXSwerve, addressable LEDs, PDH and PDP readings, and
  game-piece sensors).

---

## Adding or removing a mechanism

**Add:** copy the closest `subsystems/<name>` package (rename the class and IO,
give it unique CAN IDs and a `Constants` section with a `MOTOR` line;
`CanIdMapTest` fails loudly on a duplicate), add its IO choice to
`hardware/Backends.java`, its inputs to `HardwareSelection`, and its lines to `Resolved`
and `LiveRanges`. The class says `implements Mechanism`, and `RobotContainer` builds it
with **`add(new YourMechanism(...))`**. That puts it in the one list of mechanisms, and
from the list come its `periodic()`, its `stop()` when the robot is disabled, "enabling
moves nothing", its alerts, and `Driver/Ready`. Then drive it from a `SuperState`, and add
a **safe default for it at the top of `Superstructure.applyState`**. No test can check that
one: without it, the mechanism keeps its last command when the state changes. If it goes to
a place of its own for scoring, `applyState` must also wait for its `isAtTarget()` before
the piece is let go, beside the elevator, the arm, and the wrist; `HoldStillTest` says
`not arrived` when that is missing. Telemetry of its own goes into `Dashboard`. A copy of the elevator needs
the two alerts about its sides there too, and its `isStoppedForSides()` in `Driver/Ready`.

**Give a copy its own name.** For a copy of the arm, change these strings:

- `NAME` in `ArmIO`. This one decides whether the robot knows where the mechanism is.
- `"Arm"` in `getName()`, `Logger.processInputs(...)`, and `new TravelLimits(...)`, and every
  `"Arm/..."` key of a live value or a log output.
- `"Arm"` and the `"Arm/..."` keys in its lines in `Backends`, `HardwareSelection`, and `LiveRanges`.
  In `HardwareSelection`, every `ArmConstants` too.
- In `Resolved`, only the name of the copied class. It must be the name in `HardwareSelection`, because
  the class looks up its motor and its current limits by its own name.
- `ArmConstants` in every `.constant("...")` and description, and `"Arm: ..."` in every `.label(...)`. The snapshot
  of the live values tells you to type a number into the constant that is named there.
- `"Arm"` in the console messages and in the names for `tryUntilOk` and `warnIfUnlicensed`. In a copy of the elevator these
  are `"Elevator leader "` and `"Elevator follower "`.

`OwnNamesTest` names most places that you forgot. It reads only `HardwareSelection`, `Resolved`, `Backends`, and the
package of the copy, and finds less when the copy lies in the package of the original. So give it a package of its
own, search it for `Arm`, and run `./gradlew test` before you deploy.
Give each mechanism a section of its own in `Constants`, too: `OwnNamesTest` fails when a hood takes its numbers from
`ShooterConstants`, because a forgotten name looks the same. If two mechanisms share a section on purpose, add
it to `SHARED` in that test.
When two mechanisms use one `NAME`, both stay switched off, and an alert says so. Correct the
name and deploy. **A new mechanism always stays switched off after its first deploy**: put it
in its start position, and turn the whole robot off and on.

**Remove:** delete the package, its field, IO choice, and state handling in
`RobotContainer`, `Backends`, and `Superstructure`, its `Dashboard` lines, its entries in
`HardwareSelection`, `Resolved`, and `LiveRanges`, and its `Constants` section.

**The tests, both ways:**

- `FakeMechanisms` builds every mechanism for the other tests. Add yours to its list, and as
  a `Part` when it counts a position, or take it out.
- `ReferenceRobot` and `LiveRangesTest` name the motors of the fixed robot.
- `TuningKeySnapshotTest`, `PresetsWaitForDisableTest`, and `AutoLogOutputTest` have lists
  of live tuning keys and log names. Add or delete the lines of your mechanism.
- `SparkRestartTest` has one line for each SPARK. Add or delete yours.
- `MechanismMotorConfigTest` has one line for each motor. Add or delete yours. When you change a
  setting on purpose, change its line there.
- Some tests are about one mechanism: `ElevatorFollowerTest`, `ElevatorSimTest`, `ElevatorSysIdTest`,
  `IntakeJamTest`, `LeavingAStateTest`, `ShootingGateTest`, `ShotRefusalTest`, `StartAngleTest`,
  `TravelLimitsTest`, `TurretDeviceTest`, and single methods in `BootSeedCallersTest`,
  `ControllerRestartTest`,
  `DashboardAlertsTest`, `DerivedValuesTest`, `HardwareComboMatrixTest`,
  `HardwareValidationTest`, `HoldStillTest`, `NobodyDrivesTest`, `OverrideRuleTest`, and
  `SysIdHoldTest`. When you remove it, delete them, or let them use another one.

When you **remove** a mechanism, the compiler and `./gradlew test` name every place that
you forgot. When you **add** one, they find a mechanism that is not in the list or in
`FakeMechanisms`, but not a missing safe default in `applyState` or a missing line in
`MechanismMotorConfigTest`.

---

## Updating your copy

Your copy does not update itself. Do not paste single files of a new version over yours: the files belong
together. An old `Constants.java`, for example, does not compile with new code, because new constants are missing in it. Do
this at home, not at an event, and keep your old folder until the robot has driven with the new code:

1. Get a fresh copy of the new version in a **new folder**, as in
   [Get this code onto your computer](#2-get-this-code-onto-your-computer-5-minutes), and check that
   `./gradlew build` works before you change anything.
2. Set your team number as in [Put your team number in](#3-put-your-team-number-in-2-minutes).
3. Open both `Constants.java` files side by side, and carry **your numbers** over, one section at a time: the Hardware block
   first, then the swerve, then each mechanism. Copy the numbers and not the whole file or a whole section, so that every new
   constant stays. If a number of ours is new, read its comment: it may need one from your robot.
4. Copy your autos and paths in `src/main/deploy`: **only the files that you made or changed**, never the whole
   folder. A folder copy brings the old version's `Test - ` and `Example` files over the fixed ones, and tests
   turn red. Do not copy `pathplanner/settings.json`: the build writes the robot's numbers into it. If you changed the default constraints or made folders in PathPlanner, set them again there.
5. If a mechanism of yours began as a copy of one of ours, do **not** move its old package over. Copy our **new**
   class again, and carry over your numbers and your own logic. The old one lacks two protections, and the compiler
   does not say so: `ZeroWatch` switches a mechanism off when its motor controller forgot where it is, and
   `unsafeWhileEnabled` on each preset keeps a new number from moving an enabled mechanism. A mechanism that you wrote
   yourself needs both too, when it counts a position. With a SPARK it also needs `BootSeed.askIfTurnedOn(NAME, motor)`
   before `configure`, and `primaryEncoderPositionAlwaysOn(true)`, both as in `ArmIONeo`, or it stays off. Then enter each one as in
   [Adding or removing a mechanism](#adding-or-removing-a-mechanism): `RobotContainer`, `Superstructure`,
   `Dashboard`, `Backends`, `HardwareSelection`, `Resolved`, `LiveRanges`, and the tests. Do not
   copy these files as a whole. Your button bindings and named commands go over the same way.
6. If you changed a file of ours, make the same change in the new one. This shows what you changed, when your
   first commit was the untouched template: `git diff <first commit> --stat`.
7. Run `./gradlew build`. A red test names what is still missing. Try the robot in the simulator.
8. Read [docs/changelog.md](docs/changelog.md), and do what it says under **After this update**. Coming from 1.0.0 or older,
   also put every mechanism in its start position, and turn the whole robot off and on after the deploy. Then do
   [the first hour on a real robot](#the-first-hour-on-a-real-robot) again.

**What changed from 1.0.1 to 1.0.2**, for step 6, if you changed one of these files. All are in `src/main`, under
`java/frc/robot` unless the path says otherwise.

- These do something else now: `Robot.java`, `RobotContainer.java`, `Superstructure.java`,
  `hardware/HardwareValidation.java`, `hardware/SwerveCalibration.java`, `subsystems/leds/LEDs.java`,
  `subsystems/shooter/ShooterIONeo.java`, the other `IONeo` classes and all `IOTalonFX` classes of
  the arm, climber, elevator, intake, shooter, turret, and wrist, `subsystems/swerve/` with `GyroIOPigeon2.java`,
  `ModuleIONeo.java`, `ModuleIOTalonFX.java`, `PhoenixOdometryThread.java`, and `Swerve.java`,
  `subsystems/vision/VisionIOPhoton.java`, `util/BootSeed.java`, `util/DriveToPose.java`, `util/PhoenixUtil.java`, and
  `deploy/elastic-layout.json`.
- In these only comments or license notes changed: `Constants.java`, `Sensors.java`, `subsystems/swerve/` with
  `GyroIO.java`, `Module.java`, `ModuleIO.java`, and `ModuleIOSim.java`, `util/GeomUtil.java`,
  `util/LocalADStarAK.java`, and `util/TuningSwitch.java`.

New and changed tests are in `src/test`, and the build workflows are in `.github/workflows`.

The swerve calibration stays on the roboRIO, so you do not need to repeat it. If you have pinned its lines in
`Constants.java`, carry them over too.

---

## Dependencies

| Library | Version | Purpose |
|---|---|---|
| WPILib / GradleRIO | 2026.2.1 | Core FRC framework |
| Phoenix 6 | v26 | TalonFX (Kraken, Falcon), CANcoder, Pigeon 2, CANdle |
| PathPlannerLib | 2026.1.2 | Autonomous paths and pathfinding; loads Choreo `.traj` |
| AdvantageKit + akit-autolog | v26 | Logging and **deterministic replay** (`@AutoLog`, IO layers) |
| REVLib | 2026 | SPARK MAX (NEO, NEO 2.0, NEO 550) |
| PhotonVision (photonlib) | v2026 | The PhotonVision backend |
| LimelightHelpers | vendored | The Limelight backend (LLOS 2026.0+) |

**Do not update photonlib with "Check for updates (online)"** in WPILib VS Code. In
December 2026 its update address already served a version for WPILib 2027, which does
not work in a 2026 project. If you need a newer one, take the `photonlib.json` of a
**v2026** release from the
[PhotonVision releases](https://github.com/PhotonVision/photonvision/releases).

---

## Moving to 2027

The 2027 season replaces the roboRIO with **Systemcore**, and FIRST requires it at
official 2027 events
([FIRST's announcement](https://www.firstinspires.org/community-blog/2026-systemcore-pricing-and-availability)).
This template is for WPILib 2026 and the roboRIO, so it **cannot be used there**. A
version for WPILib 2027 **has not been published yet**, and there is no branch for it.
You can still use this one to learn, to practice, and at off-season events that allow
a roboRIO (ask the event). The Game Manual has the last word.

**The hardware decisions are the part that costs money.** Systemcore drops a list
of things the roboRIO had. The ones a small team plausibly owns: **SPI IMUs** (the
navX2-MXP and the ADIS parts, along with SPI itself), the **WPILib ultrasonic**
ping/echo class, **relays**, **servos**, and the **analog gyro**. A part that will
not plug into next year's controller is not fixed by any migrator, so work through
[`SYSTEMCORE.md`](SYSTEMCORE.md) before you buy sensors for 2027.

**Where this template stands.** Everything it drives today is CAN (TalonFX, SPARK
MAX, CANcoder, Pigeon 2, CANdle) or NetworkTables (vision), so nothing in the build
touches removed hardware. An all-CAN design is the cheap answer to Systemcore and
worth copying.

---

## First-setup checklist

Everything, in the order a season actually needs it. If you are on your first
day, do [Start here](#start-here) and
[The first hour on a real robot](#the-first-hour-on-a-real-robot) instead and come
back to this list once the robot drives.

- [ ] Team number and project name (see [Placeholders](#placeholders-and-your-team-number)); delete unused mechanism packages.
- [ ] Fill in the `Hardware` block, and each mechanism's `MOTOR` line where it differs.
- [ ] Fill every `ADD` (CAN IDs, presets, camera names, shooter target and tables).
- [ ] Confirm the CAN ID map matches your wiring; no duplicates on a bus.
- [ ] Deploy and read the boot report; clear every error and read every warning.
- [ ] Verify every `VERIFY` (frame, mass, bumpers, wheel diameter, soft limits, mechanism `INVERTED`)
      **before the first enable**, or unplug the mechanisms you have not checked.
- [ ] Check each mechanism by hand with the robot disabled (step 6 of
      [the first hour](#the-first-hour-on-a-real-robot)).
- [ ] Set up each camera: name, AprilTag pipeline, and field layout (see [Vision](#vision-limelight-or-photonvision)).
- [ ] Before every match: a FAT32 USB stick is in the roboRIO, and no alert says that no match log is being saved.
- [ ] In every auto that you made, **Reset Odometry** is unticked.
- [ ] Open Elastic and load the layout from the robot (step 4 of
      [the first hour](#the-first-hour-on-a-real-robot)). The **Setup** tab shows the alerts.
- [ ] Run [Swerve calibration](#swerve-calibration) (disabled), then paste the printed lines into `SwerveConstants`.
- [ ] First enable: on blocks, with one person ready to disable (step 6 of
      [the first hour](#the-first-hour-on-a-real-robot)).
- [ ] Fill the camera config for `Hardware.VISION` (Limelight mountings go in
      `LIMELIGHT_ROBOT_TO_CAMERA`, pushed from code at boot).
- [ ] Set `VisionConstants.FIELD_CHOICE` to the EXPLICIT AprilTag layout for your
      event (welded vs AndyMark shift every vision pose; the choice is logged), and give
      each camera the same layout: the code does not send it to them.
- [ ] Measure `ROBOT_MOI` (CAD or SysId) and type it.
- [ ] Type each mechanism's cruise speed and acceleration below its free speed.
- [ ] [Live tuning](#live-tuning) ships OFF and needs no redeploy to use. Flip the
      **Live Tuning** switch for a tuning session, paste the numbers you settle on
      back into `Constants.java` from `/Tuning/_Snapshot`, and switch it off again.
- [ ] If you have an intake, tune `ROLLER_STALL_CURRENT_AMPS` and
      `ROLLER_STALL_VELOCITY_RPS` by jamming it on purpose and watching
      `Intake/RollerStatorCurrentAmps` and `Intake/RollerVelocityRps`.
- [ ] Run the **Swerve Tests** suite; tune `AutoConstants` translation and rotation
      `kP`, and validate odometry with **Square**.
- [ ] Tune every `TUNE` (SysId for the swerve, per-mechanism gains, shooter tables).
- [ ] Type `DRIVE_kV`: the boot report's number first, your own after SysId.
- [ ] `./gradlew test` passes, then `simulateJava`, then deploy.

---

## Credits

The swerve code, the logger setup, and the `LocalADStarAK` pathfinder are adapted from
AdvantageKit's template projects by **Team 6328 (Mechanical Advantage)**, and `GeomUtil`
from their robot code. The IO layer and the deterministic replay follow their structure. The utility and hardware-abstraction design was
informed by **Team 4738 (Patribots)**. Licensed under the Apache License 2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).

<p align="center"><a href="https://groundworkrobotics.org"><img src="docs/assets/groundwork-mark.svg" width="28" height="28" alt="Groundwork Robotics"></a><br><sub>A GROUNDWORK ROBOTICS PROJECT</sub></p>
