# SystemCore checklist (2027)

In 2027 SystemCore replaces the roboRIO. It is a Raspberry Pi CM5 running
real-time Linux with an RP2350 for reconfigurable I/O, multiple CAN buses, Smart
IO, and an onboard IMU. (An Expansion Hub is a separate device that can be connected
to it.) It also drops a set of roboRIO
features, and that is the part that costs money: **no migration tool fixes a part
that will not plug in.** Work through this before you order sensors for 2027.

This template is for WPILib 2026 and the roboRIO, which cannot be used at official
2027 events. A version for WPILib 2027 (new packages, Java 25, SystemCore) has not
been published yet; see [Moving to 2027](README.md#moving-to-2027). The code side is
deliberately not on this list, because software has no shipping deadline and a
purchase order does.

## Before you order

- [ ] List every sensor and actuator in the design, including parts you already
      own and plan to reuse.
- [ ] Check each one against the table below.
- [ ] For anything in the removed column, pick the replacement now, while it is
      still a line on a bill of materials and not a robot that does not work.
- [ ] Confirm anything you are unsure about against the current WPILib 2027 docs.
      This file was last checked in December 2026 against the 2027 (pre-release)
      docs, and the API is still moving.
- [ ] Re-run this list every time the design adds a sensor. That is the moment
      the answer can change.

## Removed on SystemCore, and what to use instead

| You were going to use | Use instead |
|---|---|
| navX2-MXP or any SPI IMU (ADIS16448, ADIS16470, ADXRS450, ADXL345). SPI itself is gone. | Pigeon 2 on CAN, or SystemCore's onboard IMU |
| WPILib ping/echo `Ultrasonic` | A CAN range sensor: CTRE CANrange, Grapple LaserCAN, Playing With Fusion ToF |
| Relay (spike) | A CAN power/switch module, or a small CAN motor controller |
| `Servo` (PWM) | A CAN motor controller, or a pneumatic actuator |
| Analog gyro | Same as the IMU row |
| Analog output, analog trigger, counter, interrupts, DMA, digital glitch filter, built-in accelerometer | Usually a CAN sensor that does the job on-device |
| Nidec Brushless, Jaguar, Talon (PWM), VictorSP | Any current CAN motor controller |

## Safe, as far as we can tell

- **Anything on CAN.** Kraken X60 / TalonFX, Spark MAX / NEO, CANcoder, Pigeon 2,
  CANdle, CANrange. This template drives nothing else, which is the cheap answer
  to SystemCore and a good reason to pick CAN whenever the choice is close.
- **Vision over NetworkTables.** Limelight and PhotonVision talk to the robot
  over the network, not through a roboRIO port.
- **Digital I/O** (beam breaks, limit switches, duty-cycle absolute encoders).
  SystemCore provides DIO through Smart IO and the RP2350, but channel numbering
  and wiring will not match a roboRIO, so treat every DIO port number in this
  project as a placeholder to re-check.

## Not verified, look these up yourself

These were open questions when this file was written. A template guessing is
worse than a template saying it does not know:

- Whether WPILib ships any replacement for the removed `Ultrasonic` class.
- SystemCore's analog input model. Analog *input* is not on the published removal
  list (analog output, analog gyro and analog trigger are), but there is no
  roboRIO analog breakout, so channels and wiring change at a minimum.
- The 2027 path for the REV Color Sensor V3. SystemCore has built-in I2C ports, but
  their pin order differs from the roboRIO: SCL and SDA are swapped, so an old cable
  needs those two wires exchanged
  ([SystemcoreTesting](https://github.com/wpilibsuite/SystemcoreTesting)).
- Which navX variants, if any, survive.
- SystemCore's exact DIO channel numbering and pin assignments.
