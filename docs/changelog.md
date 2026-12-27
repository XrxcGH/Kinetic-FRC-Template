# Changelog

What changed in each version of the Kinetic FRC Template. The newest version is at the top.

## 1.0.1

Safety fixes. **Update before you drive.** Tested with unit tests and a simulated robot, not on a real one.

**What your drive team will notice**

- **Buttons**: a button pressed while the robot was disabled or in autonomous no longer acts when teleop starts. Before, a tap on a bumper could raise the climber the moment teleop began. A button that is still held when teleop starts does nothing until you let go and press it again; the sticks and the driver's A work at once.
- **SysId**: it runs only while you hold its two buttons. Before, one tap drove the robot across the room. It also stops by itself after 4 seconds, 3 m of driving, or 15 inches of elevator travel.
- **Stopping**: the swerve stops within 60 ms when nothing drives it any more. Before, an interrupted path, a path that ended while moving, or an auto that ended early could leave the robot driving.
- **Autonomous**: an error in one step ends the auto and shows a message, and the robot code keeps running. An auto that is stopped early also stops the shooter, the rollers, and the feeder.
- **Motor settings**: a motor that refuses its settings raises an alert with its name, and Ready stays off. Before, only the console said so, and the motor could run without its current limit.
- **Intake**: when you choose another state while a jam is being cleared, the roller obeys at once. Before, it ran backward for up to 0.34 s more.
- **Live tuning**: a lower travel limit above the upper one is refused with an alert, and the last good limits stay. The descriptions of five controls now say that nothing uses them yet.
- **AutoAlign**: a target outside the field, or one without a path, is reported, and the command ends. Before, it waited forever. Targets are not flipped for red; the comments now say so.
- **Wait step**: up to 20 seconds, the length of autonomous in 2026. It was 15.
- **Simulation**: no gyro alert any more, so Ready can turn on.
- **Calibration**: the printed line can be pasted over the whole line in `SwerveConstants`.
- **Log**: during the X-lock the logged swerve setpoints show the X.
- **Vision**: each rejected frame is counted once, per camera, and by name. New names: `AMBIGUOUS`, `BAD_HEIGHT`, `NOT_A_NUMBER`, and `FUTURE_TIMESTAMP`. A frame that was refused while the robot was spinning is no longer accepted afterwards, and one broken number can no longer spoil the pose for the whole match.
- **First enable**: the README has safety steps for it. Enter disables the robot, and Space is the emergency stop.
- **Vision**: when 10 camera frames in a row put the robot in the same other place, the pose really moves there after 2 seconds. Before, it could stay meters wrong for the whole match. One wrong frame never moves it.
- **PhotonVision**: the tags set the robot's heading only while it is disabled, as with a Limelight. Before, they could turn the driver's "forward" during teleop. A robot with `GYRO = NONE` and PhotonVision no longer gets its heading corrected while enabled.
- **Autonomous**: an auto does not start when the tags put the robot more than 1 m from the start of its path, and an alert says so before the match. On the way, an error of up to 2 m is corrected slowly, and the auto stops when 10 frames in a row show a bigger one. An auto whose files cannot be read now says so on the dashboard.
- **Live tuning**: a new preset position (a height or an angle) waits until the robot is disabled. Before, typing one moved an enabled mechanism at once. Gains, speeds, and trims still act at once, and the README now says so.
- **Enabling**: no mechanism moves when the robot is enabled. Everything stays where it is, also when somebody moved it by hand while the robot was disabled, until the first button or auto action. Before, the elevator, the arm, and the wrist went to their stowed position at once, and the climber drove back to its old one. Press **Start** (IDLE) to stow, and begin an auto with a stow action (`Hold` or `Idle`) if your robot needs one: a warning names what is not stowed before the match. The climber has its own warning, because `Hold` and `Idle` do not bring it in: CLIMB does, when nothing is on the hook.
- **Test mode**: enabling Test moves no mechanism either. A raised one is held and does not sink.
- **A motor controller that loses power for a moment** forgets where its mechanism is. The elevator, arm, wrist, turret, climber, or intake is then switched off, and an alert names it, until you put it in its start position and turn the robot off and on. A raised elevator or arm then sinks, as far as the brake of the motor lets it, so keep clear of it. The same happens when a controller sends nothing at startup, and the robot code starts anyway. Before, a raised elevator drove far too high. If only one reading was wrong while the controller kept answering, the mechanism works again by itself; after a gap in the answers it stays off. A restart is also found while the mechanism moves, and in a slow loop. New code does not end it: after a deploy the mechanism stays off, too. Only turn the **whole** robot off and on: the reset button of the roboRIO makes it forget what it knew, and a mechanism that reads about 0 then gets a wrong zero. A SPARK that restarts also gets its live tuning values again.
- **A swerve motor that loses power for a moment**: a drive motor that restarts and reports it no longer moves the pose, also when the report comes up to half a second late and the robot drives, turns, or sees tags meanwhile. What its wheel rolled without power is not counted. A restart that is never reported can still move the pose; the README says how far. A SPARK steer motor gets its angle from the CANcoder again, and its wheel has no power until then: an alert names the module, and Ready is off. For this, swerve and mechanism SPARKs send their status more often, about 50 more CAN messages per second each. The Dashboard warns when the CAN bus is too full.
- **The gyro**: when it comes back after a dropout, its angle is used if it kept it. A heading that the driver, an auto, or the tags set while it was gone stays; before, its old angle undid that, and "forward" was wrong. If it restarted, "forward" stays where it was, also when the report comes a little late, and a warning stays up until the driver zeroes the heading.
- **Forward is not set**: this new warning comes up when the robot is enabled and nobody has said since the start of the code where it faces, for example after the code restarted in a match. Point the robot away from the driver and press the left bumper. An auto or the tags set it too; the tags only when the heading of the robot agrees with the average of their last 10 frames.
- **Elevator**: it stops when its two sides are more than 3 inches apart, until you disable the robot. An alert says so, Ready is off, and another one says when one of its two motors does not answer.
- **Alerts**: a swerve module or a camera that does not answer is named. The loop time in the overrun alert now includes teleop driving.
- **Scoring**: the piece is released only when the wrist has arrived too, not only the elevator and the arm.
- **Shooting on the move**: the turret is told how fast the aim moves, and it counts as on target while it follows, so the robot can shoot while driving past or turning. For this, `TurretConstants.kV` now ships as 2.4, for a Kraken at 20:1. **Type your own number from the boot report if your motor or ratio is different.** Tested with a simulated turret without friction, and with an aim that moves up to 40 degrees per second; a faster one may hold the piece. Before you drive, stand still and raise `kP` until the turret stops within its tolerance: with friction, `kS` and `kV` alone cannot do that. `kS` now grows with the speed of the aim up to 2 degrees per second, so that it does not shake a turret that aims at a standing target.
- **Current limits on a SPARK**: the dashboard now says which one works. A SPARK has one limit, and `SupplyCurrentLimit` sets it. `StatorCurrentLimit` does nothing there, and its description says so. Before, it promised to protect the motor. The names of the controls did not change.
- **Rotation deadband**: `OperatorConstants.ROTATION_DEADBAND` now works; turning used the translation deadband.

**Setting up the robot**

- **Swerve calibration**: you turn one wheel at a time, so swapped CANcoder and steer motor IDs are found. The README has a check by hand for swapped drive motor IDs. A wheel that was not straight during the push, or a steer motor that does not match its encoder, stores nothing and says why.
- **Swerve**: the robot refuses to drive, and names the module and the device, when a motor controller or an encoder did not take its settings, or when a NEO module does not know its steering angle. It tries again while disabled.
- **Zero heading** no longer needs a message to the gyro to arrive.
- **Boot check**: it warns when `DRIVE_kV` is still another robot's number, or `TurretConstants.kV` is, and prints the one to type.
- **Boot**: a mechanism waits for its motor controller's first message before it decides whether to set its zero.
- **After this update**, and after every change of a start angle, a gear ratio, a direction, a CAN ID, or a motor type: put the mechanisms in their start positions, and turn the robot off and on. The motor controllers still count with the old numbers. After such a change the mechanism stays switched off until you do that, and the console says why. Before, a new `START_ANGLE` could give a zero that was wrong by the whole angle, and nothing said so. The robot code before 1.0.1 left no notes, so the first deploy cannot warn you.
- **New code while a mechanism stands near 0**: it keeps its position. Before, an arm, a wrist, or an intake whose start angle is not 0 took that for a fresh power-up, and its angle was wrong by the whole start angle. If it reads about 0 but did not stand there before, it stays switched off, and an error says so. That also happens when it sinks to 0 during a deploy, so deploy with the mechanisms in their start positions.
- **A mechanism that was moved before the robot code started**: if it reads something else than about 0 after you turned the robot on, or after only the roboRIO restarted, it stays switched off. Before, its position was used as it was, although nothing said that it was right. Leave the mechanisms in their start positions until the code runs.
- **A TalonFX does not always start to count at 0**, but at the angle of its rotor, up to one turn of the motor (6 degrees for an arm at 60:1). The code now takes that for a fresh power-up, too, and sets the start position. Before, the mechanism could stay that far off, and by its whole start angle too.
- **Limit switch**: the example in `Sensors.java` had pressed and not pressed the wrong way around for a normally open switch. If you copied it, check yours. With a normally closed switch, a wire that broke while the elevator was up set the zero up there. The example uses the new `util/HomeSwitch.java`: it believes the switch only when the mechanism moves toward it and is already close. The arm and the wrist have a `resetEncoder()` now, like the elevator, and the example uses it. The example for a through-bore encoder no longer gives an angle that is one turn off.
- **Simulation**: a Kraken arm, wrist, or intake starts at its `START_ANGLE`, and no longer at twice that angle.
- **LEDs**: `Hardware.LEDS = NONE` works for a robot without a CANdle.
- **Elastic**: the Setup tab has the Ready lights, the auto chooser, and the calibration prompt with Next and Cancel.
- **Simulation**: Q and E turn the robot on Keyboard 0.
- **Replay**: a log of a robot that refused to drive now replays that way.

**Building and docs**

- **Tests**: they keep passing when you type in your own hardware and dimensions. GitHub also runs them with a short elevator, a turret that turns to one side only, and mechanisms that do not rest at 0 degrees. New ones cover driving directions, wheel speeds, vision, shooting, buttons, and stopping.
- **macOS and Linux**: `./gradlew` runs without `chmod`, and GitHub now builds on Linux too.
- **Docs**: the README says at the top that this code is for 2026 and the roboRIO and cannot be used at official 2027 events. It no longer names a 2027 branch, which does not exist.
- **Your own mechanism**: `RobotContainer` has one list of mechanisms, and the stop at disable, "enabling moves nothing", the alerts, and Ready use it. A mechanism of your own says `implements Mechanism` and is built with `add(...)`, and a test fails when it is not in the list. `Superstructure` and `Dashboard` take the list in their constructors.
- **Docs**: the README says what else to change when you add or remove a mechanism, tests included.
- **Docs**: the README says which swerve modules need numbers from you, and NOTICE includes the licenses of LimelightHelpers and Elastic.
- **Docs**: a NOTICE file names the template's copyright and the libraries that keep their own licenses, and the README ends with the Groundwork footer.
- **Docs**: CONTRIBUTING.md, CODE_OF_CONDUCT.md, and SECURITY.md say how to help, how people treat each other, and how to report a security problem privately, and a DCO check asks outside contributors to sign off every commit in a pull request.

## 1.0.0

The first release of the Kinetic FRC Template: a state-based Java robot project for WPILib 2026 and the roboRIO, with AdvantageKit deterministic replay, swerve, PathPlanner and Choreo autonomous, Elastic, live tuning, and simulation.

- **Hardware block**: `Constants.Hardware` names what is bolted on, one line each: the drive and steer motors (Kraken X60, Kraken X44, Falcon 500, NEO, and NEO 2.0), the swerve module (SDS, WCP, and Thrifty modules, or `CUSTOM`) and its ratio, the absolute encoder, the gyro (Pigeon 2, or none), the mechanism motors, the vision backend, the LEDs, the CANivore name, and Phoenix Pro. Each mechanism has its own `MOTOR` line that starts from `MECHANISM_MOTOR`.
- **AUTO**: gear ratios, wheel diameter, top speed, robot MOI, odometry rate, and every current limit are worked out from the Hardware block when they are set to `AUTO`, and a number you type always wins. Each kV, cruise speed, and acceleration stays typed; the boot report prints the datasheet seed or the free speed beside it.
- **Boot check**: before anything is built, the robot checks the selection. Errors stop the robot code with every problem and the field to change listed in the Driver Station console; warnings print and raise a dashboard alert; notes print once. Hardware the catalogs list but this release cannot drive yet is refused at boot with what to use instead.
- **Boot report**: every selection and every resolved value, with where it came from, prints at boot and is recorded in the log's metadata under `Hardware/`.
- **Swerve calibration**: the encoder offsets and the drive and steer directions are measured in Test mode, while disabled: point the wheels forward, turn each a quarter turn, point them forward again, and push the robot. The result is stored on the roboRIO at `/home/lvuser/calibration/swerve-offsets.json`, and the robot prints a paste-ready line per module to pin in `Constants.java`.
- **Swerve calibration**: until every module has an offset and both directions, all four modules refuse to drive and an alert names the module and the missing value. A file that cannot be read counts as missing, never as zeros, and directions measured with another motor family are measured again.
- **PathPlanner**: the robot builds PathPlanner's robot model in code from the resolved hardware, and the build writes the same numbers into `pathplanner/settings.json` for the GUI (`./gradlew syncPathPlannerSettings`, also run before every test and deploy).
- **Current limits**: every swerve and mechanism motor takes its current limits from the fitted motor (a NEO gets a lower limit than a Kraken), and the live tuning ranges follow the motor too.
- **Phoenix Pro**: with `PHOENIX_PRO = true`, TalonFX motors use FOC and the swerve fuses its CANcoders; an unlicensed TalonFX raises an alert and falls back.
- **Kinetic**: the robot publishes `/Kinetic/FieldFrame` (`wpilib-blue-corner`), beside the `frc-tuning/1.1` live tuning manifest, the `frc-auto/1.0` routine composer, and the Elastic layout on port 5800. Kinetic's FRC support is coming in Kinetic 2.x.
- **Dashboard**: alerts name an uncalibrated swerve, each hardware warning from the boot check, and a motor, gyro, module, or camera that stops answering. With `GYRO = NONE` there is no gyro alert, and Driver/Ready does not wait for a gyro that is not fitted.
- **Simulation**: `./gradlew simulateJava` drives the swerve and every mechanism with physics, from the resolved motors; the swerve needs no calibration in simulation.
- **Tests**: 24 test classes cover the hardware catalogs and every combination of them, the boot check, AUTO and typed-wins, swerve calibration, PathPlanner sync, the live tuning keys, and the field frame. A GitHub Actions workflow runs the build and every test on each push and pull request.
