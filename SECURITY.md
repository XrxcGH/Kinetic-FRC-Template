# Security

## Reporting a problem

Please report security problems privately, not in a public issue. Use GitHub's private vulnerability reporting on this repository: open the [Security tab](https://github.com/XrxcGH/Kinetic-FRC-Template/security) and choose **Report a vulnerability**. We aim to reply within 7 days.

**Safety comes first.** If the template can make a robot move when it should not (a mechanism that moves while disabled, an uncalibrated swerve that drives, or a live tuning change that gets past its range or the field lockout), say so in the first line of the report. Those reports are handled before any other.

Report the same way if you find private data in the repository or its history, such as an email address, a person's contact details, or a team's private data.

Problems in WPILib or a vendor library (Phoenix 6, REVLib, PathPlannerLib, AdvantageKit, or PhotonVision) go to their makers.

## What the template is built to resist

The template is robot code that teams copy and change. Its threat model:

- **A bad hardware selection never runs.** Before anything is built, the boot check stops the robot code on an error, with every problem and the field to change listed in the Driver Station console.
- **An uncalibrated swerve does not drive.** On a real robot, if any module is missing its encoder offset or a motor direction, all four modules refuse to drive.
- **Live tuning is bounded.** It ships off, and by default a power cycle turns it off again. Attaching an FMS forces it off for the whole match. Every value is clamped to its range on the robot, current and soft limits wait for the next disable, and `LoggingConstants.TUNING_AVAILABLE = false` removes it from the deployed code.
- **The robot's network is the boundary.** As on every WPILib robot, NetworkTables has no password: anyone on the robot's network can read and write its topics, the `/Tuning/` topics among them. The limits above are what keep a tuning change safe. Keep the robot's network private.
- **CAN IDs are checked.** `./gradlew test` fails on a duplicate or out-of-range CAN ID and names the field.
- **No team data and no secrets.** The template ships placeholders and team number 0, and no keys or passwords.

## Supported versions

Only the latest release gets fixes. A team's copy does not update itself: read [docs/changelog.md](docs/changelog.md), and follow [Updating your copy](README.md#updating-your-copy) in the README.
