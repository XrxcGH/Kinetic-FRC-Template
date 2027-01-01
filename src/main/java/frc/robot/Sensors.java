package frc.robot;

/**
 * ============================================================================
 *  SENSOR CATALOG & INTEGRATION GUIDE  (reference only - nothing is wired up)
 * ============================================================================
 *
 * By design, NO subsystem in this template reads a sensor. Mechanisms are pure
 * actuators, and the {@link Superstructure} advances state on operator input /
 * timers by default. This file is the catalog: for every popular FRC sensor it
 * gives (1) an integration note and (2) ready-to-paste reference code, all in
 * comment blocks so it compiles with zero dependencies and nothing runs until
 * you choose to add it.
 *
 * ---------------------------------------------------------------------------
 *  READ THIS BEFORE YOU BUY: 2027 AND SYSTEMCORE
 * ---------------------------------------------------------------------------
 *  In 2027 Systemcore replaces the roboRIO, and it drops some of the ports and
 *  classes this catalog uses. A sensor that cannot plug into next year's
 *  controller is a purchase, not a bug, so no migration tool fixes it. Entries
 *  below that are affected say so on their own line, and SYSTEMCORE.md at the
 *  project root is the short checklist to work through before you order parts.
 *  The short version: CAN sensors are the safe answer, which is why everything
 *  this template actually drives (Kraken, Spark MAX, CANcoder, Pigeon 2, CANdle)
 *  is already on CAN.
 *  DIO (entries 1, 2, 6) still exists on Systemcore through its Smart IO, but
 *  channel numbers and wiring will not match a roboRIO, so treat every DIO port
 *  number below as a placeholder to re-check.
 *
 * ---------------------------------------------------------------------------
 *  HOW TO ADD A SENSOR TO A MECHANISM / THE STATE MACHINE  (the general recipe)
 * ---------------------------------------------------------------------------
 *  1. Add a field for the sensor to the subsystem's IO layer, OR keep it here in
 *     a small `Sensors` wrapper the Superstructure owns. For DETERMINISTIC AKit
 *     REPLAY, the sensor reading must be LOGGED: put it in an IO @AutoLog inputs
 *     struct (e.g. add `public boolean beamBroken = false;` to IntakeIOInputs and
 *     fill it in IntakeIOTalonFX.updateInputs), then read `inputs.beamBroken`.
 *     A sensor read directly here (not through an IO) will NOT replay.
 *     Make every DIO and analog sensor `static`, as below: a port can be used only once, and
 *     the tests build some parts of the robot more than once.
 *  2. Expose a boolean/double getter (e.g. `hasPiece()`, `distanceMeters()`).
 *  3. Use it where a decision is made - most often a Superstructure transition,
 *     e.g. change {@code SuperState.INTAKE} to auto-advance to HOLD:
 *        if (state == SuperState.INTAKE && intake.hasPiece()) state = HOLD;
 *  4. Wire "has game piece" into the LEDs supplier in RobotContainer
 *     (currently a placeholder {@code () -> false}).
 *
 *  WHAT TO CHANGE PER SENSOR TYPE:
 *   - DIGITAL (beam break, limit switch): a channel number (DIO port) and the
 *     "tripped" polarity (which boolean value means "present"). Output: boolean.
 *   - CAN (CANrange, CANcoder): a CAN ID and device config; output: a distance or
 *     angle (double). No DIO/analog channel needed.
 *   - ANALOG (ultrasonic MaxBotix, potentiometer): an analog channel and a
 *     voltage->units scale + offset. Output: double.
 *   - I2C / onboard (REV Color Sensor V3): a port (kOnboard/kMXP); output: a Color
 *     / proximity. Watch the well-known I2C-lockup caveat (below).
 *   - ABSOLUTE ENCODER (Through Bore, CANcoder): a channel/ID and a zero offset;
 *     use it to SEED a mechanism's position at boot (see Arm's note on this).
 *   - VENDOR ToF (LaserCAN, PlayingWithFusion): also add the vendordep JSON.
 * ============================================================================
 *
 * ---------------------------------------------------------------------------
 *  1) BEAM BREAK  (digital, DIO) - the most common game-piece detector
 * ---------------------------------------------------------------------------
 *  Integration: cheapest, most reliable "is a piece here" sensor. Most break
 *  the beam -> pull the DIO LOW, so `get()` reads false when a piece is present.
 *  Change: DIO_PORT; flip TRUE_WHEN_BROKEN if your wiring is inverted.
 *
 *    import edu.wpi.first.wpilibj.DigitalInput;
 *
 *    private static final DigitalInput beamBreak = new DigitalInput(DIO_PORT);
 *    private static final boolean TRUE_WHEN_BROKEN = true;
 *    public boolean hasPiece() {
 *        boolean beamIntact = beamBreak.get();          // true = beam unbroken
 *        return TRUE_WHEN_BROKEN ? !beamIntact : beamIntact;
 *    }
 *    // Debounce single-loop noise (import edu.wpi.first.math.filter.Debouncer;):
 *    //   private final Debouncer db = new Debouncer(0.04, Debouncer.DebounceType.kBoth);
 *    //   ... and in a method that runs once per loop: boolean steady = db.calculate(hasPiece());
 *
 * ---------------------------------------------------------------------------
 *  2) LIMIT SWITCH  (digital, DIO) - hard-stop / home detection
 * ---------------------------------------------------------------------------
 *  Integration: correct the count of an arm/wrist/elevator that is a little off,
 *  each time it comes back to its hard stop.
 *  Change: DIO_PORT, NORMALLY_OPEN, and which mechanism. Wire the switch between
 *  signal and ground. A broken wire then looks like "pressed" on a normally CLOSED
 *  switch, also while the mechanism is raised, and like "never pressed" on a normally
 *  OPEN one. util/HomeSwitch.java therefore believes the switch only when the mechanism
 *  was moving toward it, and the switch stays pressed for half a second.
 *  THIS CORRECTS ONE DIRECTION ONLY. A mechanism that is nearer to the switch than it
 *  counts reaches the switch, and is corrected. One that is farther away than it counts
 *  stops short of the switch, and stays wrong, with every target off by as much. One that is
 *  off by more than HomeSwitch may correct stays wrong too, and can push on its hard stop. The
 *  code cannot repair that, so the alert below tells you. It also finds a broken wire.
 *  An error smaller than the distance at which the switch closes stays, and nothing says so.
 *  So mount the switch where it closes just above the hard stop, and measure that distance.
 *  No preset may be near the switch, except the hard stop itself: a mechanism that stands on a
 *  pressed switch, but above its hard stop, can get a zero that is off by that much. And a contact
 *  that flickers all the time is neither used nor reported.
 *
 *    import edu.wpi.first.wpilibj.Alert;
 *    import edu.wpi.first.wpilibj.Alert.AlertType;
 *    import edu.wpi.first.wpilibj.DigitalInput;
 *    import edu.wpi.first.wpilibj.RobotBase;
 *    import frc.robot.util.HomeSwitch;
 *    private static final DigitalInput limit = new DigitalInput(DIO_PORT);
 *    // It rests at 0 in. The switch closes 0.4 in above that. It corrects up to 1 in. True: the
 *    // switch is at the lower end.
 *    private final HomeSwitch home = new HomeSwitch(NORMALLY_OPEN, 0.0, 0.4, 1.0, true);
 *    private final Alert switchDisagrees = new Alert("The elevator's count and its limit switch do not agree about "
 *        + "whether it is at its start position. Check the switch. If it is fine, the count is wrong: put the "
 *        + "elevator in its start position, and turn the whole robot off and on.", AlertType.kWarning);
 *    // in Superstructure.periodic(), after the mechanisms:
 *    //   boolean wrong = home.mustCorrect(limit.get(), elevator.getPositionInches());
 *    //   if (wrong && !elevator.isZeroLost()) { elevator.resetEncoder(); } // or arm, wrist
 *    //   switchDisagrees.set(RobotBase.isReal() && home.disagrees()); // no switch in the simulation
 *    // resetEncoder() sets the ELEVATOR to 0, and the ARM and WRIST to START_ANGLE, so
 *    // the switch must be where the mechanism rests at power-up. Never call only
 *    // io.resetPosition(): the zero check then takes the jump for a lost zero.
 *    // Do not leave out isZeroLost(): a count that is lost can say anything.
 *    // Tip: a Kraken can also use a hardware reverse/forward limit via
 *    // HardwareLimitSwitchConfigs (config.HardwareLimitSwitch.*), no DIO needed.
 *
 * ---------------------------------------------------------------------------
 *  3) CTRE CANrange  (CAN, time-of-flight proximity) - 1-300 cm, 100 Hz
 * ---------------------------------------------------------------------------
 *  Integration: a CAN distance sensor with on-device proximity detection - great
 *  for intakes. Uses Phoenix 6 (already a vendordep). For REPLAY, log both
 *  getIsDetected() and getDistance() into your IO inputs.
 *  Change: CAN_ID; THRESHOLD_METERS (the "detected" distance).
 *
 *    import com.ctre.phoenix6.hardware.CANrange;
 *    import com.ctre.phoenix6.configs.CANrangeConfiguration;
 *
 *    private final CANrange canRange = new CANrange(CAN_ID);
 *    { // in the constructor:
 *        CANrangeConfiguration cfg = new CANrangeConfiguration();
 *        cfg.ProximityParams.ProximityThreshold = THRESHOLD_METERS; // e.g. 0.1
 *        canRange.getConfigurator().apply(cfg);
 *    }
 *    public double distanceMeters() { return canRange.getDistance().getValueAsDouble(); }
 *    public boolean isDetected()    { return canRange.getIsDetected().getValue(); }
 *
 * ---------------------------------------------------------------------------
 *  4) REV Color Sensor V3  (I2C) - color + IR proximity (game-piece ID)
 * ---------------------------------------------------------------------------
 *  Integration: reads color (to tell alliance/game-piece colors apart) and a
 *  short-range IR proximity. REVLib is already a vendordep.
 *  Change: PORT (kOnboard or kMXP); compare against known target colors.
 *  CAUTION: the onboard I2C port has a well-documented lockup risk that can
 *  hang the roboRIO loop - many teams use the MXP port or avoid I2C entirely.
 *  2027, NOT VERIFIED: Systemcore has neither the roboRIO onboard I2C port nor
 *  the MXP connector in the same form, and we could not confirm what the
 *  replacement path for this sensor is. If telling game pieces apart by color
 *  matters to your 2027 design, plan on a CAN sensor and read REV's own guidance
 *  before you order.
 *
 *    import com.revrobotics.ColorSensorV3;
 *    import edu.wpi.first.wpilibj.I2C;
 *    import edu.wpi.first.wpilibj.util.Color;
 *
 *    private final ColorSensorV3 colorSensor = new ColorSensorV3(I2C.Port.kOnboard);
 *    public Color getColor()      { return colorSensor.getColor(); }
 *    public int   getProximity()  { return colorSensor.getProximity(); } // higher = closer
 *    public boolean isTargetColor(Color target, double tol) {
 *        Color c = getColor();
 *        return Math.abs(c.red - target.red) < tol
 *            && Math.abs(c.green - target.green) < tol
 *            && Math.abs(c.blue - target.blue) < tol;
 *    }
 *
 * ---------------------------------------------------------------------------
 *  5) ULTRASONIC  (cheap distance) - PREFER A CAN RANGE SENSOR
 * ---------------------------------------------------------------------------
 *  Integration: cheap distance, but noisy and cross-talk prone; usually filtered.
 *  2027: this entry used to show WPILib's ping/echo ultrasonic class. Systemcore
 *  removes it outright, so a team following that advice would buy a sensor and
 *  write code with nowhere to run next year. Use a CAN range sensor instead:
 *  entry 3 (CTRE CANrange), entry 9 (Grapple LaserCAN) or entry 10 (Playing With
 *  Fusion). They cost more, which is why this is a decision to make before the
 *  order goes in rather than after.
 *  Still fine on 2026 if you already own an analog MaxBotix:
 *  Change: ANALOG_CHANNEL; VOLTS_TO_METERS scale for your specific sensor.
 *
 *    import edu.wpi.first.wpilibj.AnalogInput;
 *    private static final AnalogInput ultra = new AnalogInput(ANALOG_CHANNEL);
 *    public double distanceMeters() { return ultra.getVoltage() * VOLTS_TO_METERS; }
 *
 *  NOT VERIFIED: analog INPUT is not on the published 2027 removal list (analog
 *  output, analog gyro and analog trigger are), but Systemcore has no roboRIO
 *  analog breakout and routes I/O through Smart IO, so the channel numbering and
 *  the wiring change even if the class survives. Check the 2027 docs first.
 *
 * ---------------------------------------------------------------------------
 *  6) REV Through Bore ABSOLUTE ENCODER  (duty-cycle on a DIO)
 * ---------------------------------------------------------------------------
 *  Integration: absolute shaft angle - use it to SEED a mechanism's position at
 *  boot so an arm/turret/wrist knows its true angle without a homing move. KEEP THE
 *  BootSeed LINES, also with entries 7 and 8, and seed after them: a mechanism that BootSeed
 *  does not know is switched off on a real robot. For REPLAY, log the angle.
 *  Change: DIO_PORT; OFFSET_ROTATIONS (reading with the mechanism at 0).
 *  Only for an encoder that turns 1:1 with the mechanism, and for a travel well below
 *  360 degrees: with more, two places give the same reading. The shipped turret (-180 to
 *  180) must not start near its ends, because there the angle can be one turn off.
 *
 *    import edu.wpi.first.wpilibj.DriverStation;
 *    import edu.wpi.first.wpilibj.DutyCycleEncoder;
 *    private boolean seeded; // entries 7 and 8 use it, too
 *    private static final DutyCycleEncoder throughBore = new DutyCycleEncoder(DIO_PORT);
 *    public double angleDegrees() {
 *        // get() is 0 to 1 and jumps where it wraps around. This puts the jump on the far
 *        // side of the travel.
 *        double middle = (MIN_ANGLE + MAX_ANGLE) / 2.0;
 *        return edu.wpi.first.math.MathUtil.inputModulus( // 1:1 on the mechanism
 *            (throughBore.get() - OFFSET_ROTATIONS) * 360.0, middle - 180.0, middle + 180.0);
 *    }
 *    // Seed at boot, but only from a real reading. It needs a moment after power-up, and
 *    // an encoder that is not there reads a number, too:
 *    //   seeded = throughBore.isConnected() && PhoenixUtil.tryUntilOk(5, "Arm angle",
 *    //       () -> motor.setPosition(angleDegrees() / 360.0)); // did the motor controller take it?
 *    //   An ELEVATOR has two motors, and stops when they do not agree: set the follower to the same
 *    //   height, too, with a tryUntilOk of its own, as the constructor does with 0. With SPARKs and
 *    //   FOLLOWER_OPPOSES_LEADER = true, to MINUS the height. That fits this code, but nobody has tried
 *    //   on a real robot which way such a follower counts (README, "Known limits").
 *    //   if (seeded) { BootSeed.positionIsKnown(NAME); }
 *    //   else { DriverStation.reportError("No through-bore encoder, or the motor did not take its angle", false); }
 *    // With a SPARK: SparkUtil.tryUntilOk(...) and encoder.setPosition(angleDegrees()). All this
 *    // belongs in the constructor: once the robot runs, positionIsKnown() is too late.
 *    // positionIsKnown() overrules BootSeed, which can still say in the console that the
 *    // mechanism stays off. Without a seed it must not move. In updateInputs(), replace
 *    // gaveNoPosition:
 *    //   inputs.noZeroAtBoot = !seeded;
 *    // Delete the method of this mechanism in BootSeedCallersTest.
 *
 * ---------------------------------------------------------------------------
 *  7) CTRE CANcoder  (CAN absolute encoder)
 * ---------------------------------------------------------------------------
 *  Integration: the cleanest absolute angle option on a Phoenix bus. For an arm,
 *  prefer FUSING it into the TalonFX instead of reading it here. For a CANcoder that turns 1:1
 *  with the arm, all four of these belong in the constructor, before the config is applied:
 *    //   config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
 *    //   config.Feedback.FeedbackRemoteSensorID = CAN_ID;
 *    //   config.Feedback.RotorToSensorRatio = ArmConstants.GEAR_RATIO;
 *    //   config.Feedback.SensorToMechanismRatio = 1.0; // INSTEAD of the line there with GEAR_RATIO
 *    // import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
 *  Without the last one the angle is divided by GEAR_RATIO, and the travel limits protect nothing. At 0
 *  that looks right. So before the first enable, robot DISABLED, move the arm by hand to a place well AWAY
 *  from 0, and check that Arm/PositionDeg says the angle at which it really stands.
 *  This check does not test the motor's direction. With a CANcoder, a wrong INVERTED drives the arm to its
 *  hard stop. So then enable with everyone clear of the arm and a finger on the key that disables, push the
 *  operator's right stick up only a little, and check that the arm goes up and Arm/PositionDeg rises. If it
 *  goes down, disable at once, and change INVERTED.
 *  FusedCANcoder needs Phoenix Pro. Without it (the template ships PHOENIX_PRO = false) the TalonFX falls
 *  back to RemoteCANcoder and reports a fault.
 *  Keep the BootSeed lines, and read entry 6. When you seed from it, do as there, with
 *  cancoder.isConnected(). When you FUSE it, the TalonFX always knows the angle: delete only
 *  the BootSeed.writeStart(...) part, and write this after the BootSeed lines:
 *    //   seeded = cancoder.getAbsolutePosition().waitForUpdate(0.5).getStatus().isOK();
 *    //   if (seeded) { BootSeed.positionIsKnown(NAME); }
 *    //   else { DriverStation.reportError("The CANcoder does not answer", false); }
 *    // and in updateInputs(), instead of gaveNoPosition: inputs.noZeroAtBoot = !seeded;
 *  When the TalonFX has no power for more than about a second while the code runs, the mechanism is
 *  switched off all the same, although its angle is right: turn the whole robot off and on.
 *  Change: CAN_ID; MagnetOffset (rotations); SensorDirection.
 *
 *    import com.ctre.phoenix6.hardware.CANcoder;
 *    import com.ctre.phoenix6.configs.CANcoderConfiguration;
 *    private final CANcoder cancoder = new CANcoder(CAN_ID);
 *    { CANcoderConfiguration cfg = new CANcoderConfiguration();
 *      cfg.MagnetSensor.MagnetOffset = OFFSET_ROTATIONS;
 *      cancoder.getConfigurator().apply(cfg); }
 *    public double angleDegrees() { return cancoder.getAbsolutePosition().getValueAsDouble() * 360.0; }
 *
 * ---------------------------------------------------------------------------
 *  8) ANALOG POTENTIOMETER  (analog absolute-ish angle/position)
 * ---------------------------------------------------------------------------
 *  Keep the BootSeed lines, and seed after them as in entry 6. Nothing says whether a
 *  potentiometer is there: seed only from an angle that is well inside its range. On an
 *  elevator, set the follower too, as entry 6 says: to MINUS the height with opposed SPARKs.
 *  Change: ANALOG_CHANNEL; FULL_RANGE (units across 0-5 V) and OFFSET.
 *
 *    import edu.wpi.first.wpilibj.AnalogPotentiometer;
 *    // AnalogPotentiometer(channel, fullRange, offset): scales 0-1 * fullRange + offset
 *    private static final AnalogPotentiometer pot =
 *        new AnalogPotentiometer(ANALOG_CHANNEL, FULL_RANGE_DEG, OFFSET_DEG);
 *    public double angleDegrees() { return pot.get(); }
 *
 *  2027, NOT VERIFIED: same analog caveat as entry 5. The class is not on the
 *  removal list, but Systemcore has no roboRIO analog breakout, so the channel
 *  and the wiring change. A CANcoder (entry 7) sidesteps the question entirely.
 *
 * ---------------------------------------------------------------------------
 *  9) GRAPPLE LaserCAN  (CAN time-of-flight) - REQUIRES A VENDORDEP
 * ---------------------------------------------------------------------------
 *  Integration: popular high-accuracy ToF over CAN. Add the GrappleHook /
 *  "GrappleRobotics" vendordep first (Install New Libraries -> URL), then:
 *  Change: CAN_ID; ranging mode / region of interest.
 *
 *    // import au.grapplerobotics.LaserCan;
 *    // private final LaserCan laser = new LaserCan(CAN_ID);
 *    // public double distanceMeters() {
 *    //     var m = laser.getMeasurement();
 *    //     return (m != null && m.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT)
 *    //         ? m.distance_mm / 1000.0 : Double.NaN;
 *    // }
 *
 * ---------------------------------------------------------------------------
 * 10) PLAYING WITH FUSION Time-of-Flight  (CAN) - REQUIRES A VENDORDEP
 * ---------------------------------------------------------------------------
 *  Integration: add the "Playing With Fusion" vendordep, then:
 *  Change: CAN_ID; ranging mode; sample time.
 *
 *    // import com.playingwithfusion.TimeOfFlight;
 *    // private final TimeOfFlight tof = new TimeOfFlight(CAN_ID);
 *    // { tof.setRangingMode(TimeOfFlight.RangingMode.Short, 24); }
 *    // public double distanceMeters() { return tof.getRange() / 1000.0; } // mm -> m
 *
 * ---------------------------------------------------------------------------
 * 11) IMU  (Pigeon 2 / navX) - NOTE
 * ---------------------------------------------------------------------------
 *  The drivetrain already owns a Pigeon 2 (see swerve GyroIOPigeon2 /
 *  SwerveConstants). Add a standalone IMU only for a non-drive need. Pigeon 2 is Phoenix 6:
 *  `new com.ctre.phoenix6.hardware.Pigeon2(CAN_ID)`; navX is `AHRS` from the
 *  Studica/Kauai vendordep.
 *  2027, NOT VERIFIED: the navX2-MXP is an SPI/MXP device, and SPI plus every SPI
 *  IMU is removed on Systemcore, which also carries an IMU of its own. We could
 *  not confirm which navX variants survive, so treat navX as an open question for
 *  2027 and Pigeon 2 on CAN as the answer that is safe either way.
 * ============================================================================
 */
public final class Sensors {
    private Sensors() {} // Reference catalog only - never instantiated.
}
