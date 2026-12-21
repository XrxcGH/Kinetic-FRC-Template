# Changelog

What changed in each version of the Kinetic FRC Template. The newest version is at the top.

## Unreleased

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
