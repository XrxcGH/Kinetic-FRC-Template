package frc.robot;

import com.ctre.phoenix6.CANBus;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;

import frc.robot.hardware.AbsEncoder;
import frc.robot.hardware.GamePieceSensor;
import frc.robot.hardware.Gyro;
import frc.robot.hardware.LedBackend;
import frc.robot.hardware.ModuleRatio;
import frc.robot.hardware.Motor;
import frc.robot.hardware.PowerBackend;
import frc.robot.hardware.SwerveModule;
import frc.robot.hardware.VisionBackend;

/**
 * =============================================================================
 *  THE ONE AND ONLY CONSTANTS FILE
 * =============================================================================
 *
 * Every tunable number and boolean for the whole robot lives here, grouped by
 * subsystem in a nested {@code static final class}. The swerve drivetrain
 * constants are included too, in {@link SwerveConstants} - there is no separate
 * swerve constants file, so everything the robot needs is in this one place.
 *
 * ARCHITECTURE: this project is STATE-BASED, not command-based. The subsystems
 * are plain actuator classes with setpoint setters + getters; the
 * {@link frc.robot.Superstructure} state machine drives every
 * mechanism to the right setpoint for the current robot state. There are no
 * Command factories or button-to-command bindings for mechanisms. (The WPILib
 * command framework is used only where an external tool requires it: PathPlanner
 * autos and SysId characterization.)
 *
 * MOTORS: name yours in the Hardware block below. Every mechanism runs on a CTRE
 * TalonFX (Kraken, Falcon) or on a REV SPARK MAX (NEO, NEO 2.0).
 *
 * Intended workflow:
 *   1. Copy this template.
 *   2. Delete the subsystems you do not use (and their constant sections here).
 *   3. Fill in the real values (search for the markers below).
 *   4. Deploy - the project is wired to work as soon as the numbers are real.
 *
 * ------------------------------- MARKERS -------------------------------------
 *   TUNE   - a control gain / profile value to dial in on the robot. The
 *            placeholder is a safe, gentle starting point, not a final value.
 *   VERIFY - a physical measurement (gear ratio, offset, limit) that must be
 *            confirmed against the real hardware before the gains above it mean
 *            anything.
 *   ADD    - something you must supply (a CAN ID, a preset, a field position).
 *   LIVE   - this value is ALSO published as a live tunable, so it can be moved
 *            from a dashboard during a session without a redeploy. The label,
 *            the unit and the range the ROBOT enforces are declared next to the
 *            mechanism that uses it (e.g. subsystems/arm/Arm.java), not here.
 *            The number below is still the one that ships and the one every
 *            reboot returns to: a live edit lives in RAM and dies at the next
 *            boot. See TUNING-PROTOCOL.md.
 *   FIXED   - deliberately NOT live-tunable. These describe what the robot IS
 *            rather than how it behaves: gear ratios, wheel sizes, CAN IDs,
 *            motor inversions, encoder offsets, frame dimensions. Changing one
 *            of them from a dashboard makes the code stop matching the robot it
 *            is driving, with nothing in source control to explain why, and the
 *            symptom (odometry that drifts, a mechanism whose zero moved) shows
 *            up hours later and looks like something else entirely. Edit them
 *            here, rebuild, redeploy; that is a change worth a commit.
 *   AUTO    - the value is worked out from the {@link Hardware} block (for
 *            example a gear ratio from the swerve module, a current limit from
 *            the motor). The robot logs every AUTO value at boot with how it was
 *            derived. Type a number over AUTO to override it: a typed number
 *            always wins, and the boot log says it was typed.
 *
 * WHICH VALUES ARE LIVE-TUNABLE. Everything a team adjusts at an event - gains,
 * setpoints, speeds, tolerances, debounce times, current limits, soft limits -
 * carries a LIVE marker. Nothing happens until somebody switches live tuning on
 * at runtime (LoggingConstants.TUNING_MODE ships false and an attached FMS
 * forces it off), so a team that changes nothing gets exactly the numbers below.
 *
 * ------------------------------ CONVENTIONS ----------------------------------
 *   - Every value carries its unit in the trailing comment (inches, degrees,
 *     amps, m/s, rotations, ...).
 *   - Phoenix 6 closed-loop gains are VOLTAGE-based: output in volts, position
 *     error in MECHANISM ROTATIONS, velocity error in rotations/sec. Angles and
 *     heights below are stored in human units (degrees / inches) and converted
 *     to rotations inside the subsystem.
 *
 * ============================= CAN ID MAP ====================================
 * All devices share one CAN bus; naming a CANivore moves every CTRE motor,
 * encoder, the Pigeon 2, and the CANdle onto it (SPARKs stay on the roboRIO's bus).
 * The bus is chosen in {@link Hardware}: {@link Hardware#CANIVORE_NAME} is blank
 * for the roboRIO's bus, or the CANivore's name. IDs must be UNIQUE across all
 * devices on a bus (0-62 for Phoenix devices). This template ships with a
 * conflict-free map so it builds and simulates out of the box:
 *
 *    1        Pigeon 2 IMU
 *    2/3/4    Front Left  swerve  drive / steer / CANcoder
 *    5/6/7    Front Right swerve  drive / steer / CANcoder
 *    8/9/10   Back Left   swerve  drive / steer / CANcoder
 *    11/12/13 Back Right  swerve  drive / steer / CANcoder
 *    14/15    Elevator    leader / follower   (Kraken X60)
 *    16       Arm         pivot               (Kraken X60)
 *    17       Turret      rotator             (Kraken X60)
 *    18/19    Shooter     top / bottom flywheel (Kraken X60)
 *    20/21    Intake      pivot / roller      (Kraken X60)
 *    22       Indexer     roller              (Kraken X60)
 *    23       Climber     winch               (Kraken X60)
 *    24       CANdle      LED controller
 *    25       Wrist       end-effector pitch  (Kraken X60)
 *    26       End Effector roller claw        (Kraken X60)
 *
 *   Sensors are NOT wired into any subsystem by default - see Sensors.java for
 *   the reference catalog + integration notes, and reserve CAN IDs / DIO / analog
 *   channels for the sensors you actually add.
 * =============================================================================
 */
public final class Constants {

    private Constants() {} // Utility class - never instantiated.

    /**
     * "Work it out." A number set to AUTO is derived from the {@link Hardware}
     * block (frc.robot.hardware.Derived holds every formula) and logged at boot
     * with how it was derived. Type a number in its place to override it; the
     * typed number always wins. Code never reads an AUTO field directly: it reads
     * frc.robot.hardware.Resolved, which applies that rule, so an AUTO can never
     * reach a motor as NaN.
     *
     * A kV, a profile cruise speed (MAX_VELOCITY), and a profile acceleration
     * are never AUTO: they stay typed until tuning suggests them. The boot log
     * prints the motor's datasheet kV seed beside a typed kV, as information.
     */
    public static final double AUTO = Double.NaN;

    // =========================================================================
    //  HARDWARE  (what is bolted on: one line per choice)
    // =========================================================================
    /**
     * Every motor, swerve module, and electronics choice on the robot, one line
     * each. Changing one line swaps the IO classes that are built, the motor
     * models, every AUTO value that depends on it, and the current-limit
     * defaults. Example: DRIVE_MOTOR = Motor.NEO turns the drivetrain into a NEO
     * drivetrain; STEER_MOTOR is AUTO, so the steering follows.
     *
     * The robot checks the whole combination at boot (frc.robot.hardware
     * .HardwareValidation) and refuses to start with a list of what to change if
     * it is impossible (a ratio that belongs to another module, a motor the
     * module cannot hold, a vendordep that is missing). The build runs the same
     * check, so most mistakes never reach the robot.
     *
     * FIXED, every line: each one says what hardware is on the robot.
     */
    public static final class Hardware {
        public static final Motor DRIVE_MOTOR = Motor.KRAKEN_X60;              // ADD: the four swerve drive motors
        public static final Motor STEER_MOTOR = Motor.AUTO;                    // AUTO = the module's usual steer motor for DRIVE_MOTOR
        public static final SwerveModule SWERVE_MODULE = SwerveModule.SDS_MK4I; // ADD
        public static final ModuleRatio MODULE_RATIO = ModuleRatio.L3_PLUS;     // ADD: CUSTOM means type SwerveConstants.DRIVE_GEAR_RATIO
        public static final AbsEncoder ABS_ENCODER = AbsEncoder.AUTO;          // AUTO = the module's usual absolute encoder
        public static final Gyro GYRO = Gyro.PIGEON2;                          // ADD: PIGEON2 or NONE (the others in the list are not supported yet)
        public static final Motor MECHANISM_MOTOR = Motor.KRAKEN_X60;          // every mechanism's MOTOR line starts from this
        public static final VisionBackend VISION = VisionBackend.LIMELIGHT;    // ADD: NONE turns vision off
        public static final LedBackend LEDS = LedBackend.CANDLE;               // ADD: CANDLE or NONE
        public static final PowerBackend POWER = PowerBackend.NONE;            // per-channel current from the PDH or PDP
        public static final GamePieceSensor GAME_PIECE_SENSOR = GamePieceSensor.NONE; // the LEDs' "has game piece" input
        public static final String CANIVORE_NAME = "";                         // "" = every device on the roboRIO's CAN bus; else the CANivore's name
        public static final boolean PHOENIX_PRO = false;                       // a license, not hardware: FOC and the fused CANcoder
    }

    /** Main-loop / simulation timestep (seconds). Used by every physics sim and
     *  by ChassisSpeeds discretization - the ONE place 0.02 is written. */
    public static final double LOOP_PERIOD_SECS = 0.02;

    // ---- Boot encoder seeding: telling a POWER CYCLE from a CODE REDEPLOY ----
    // A TalonFX (and a Spark MAX) keeps its encoder position when you redeploy
    // code and only resets it to zero when the motor controller loses power. So a
    // mechanism that seeds its encoder unconditionally at boot will, on a
    // redeploy, redefine wherever the arm happens to be sitting as START_ANGLE.
    // Soft limits, gravity compensation and the next stow are then all computed
    // from a lie, and the stow drives the mechanism into its hard stop at full
    // Motion Magic speed. Each IO therefore asks util/BootSeed.java first. The
    // table at its top has every case. When the robot code cannot know where a
    // mechanism is, the mechanism stays off until the robot was turned off and on.
    //
    // These say how far a mechanism may sink or be pushed while no code runs
    // without counting as moved.
    public static final double REDEPLOY_DETECT_DEG = 2.0;       // rotating axes (arm, wrist, turret, intake pivot)
    public static final double REDEPLOY_DETECT_INCHES = 0.5;    // the elevator
    public static final double REDEPLOY_DETECT_ROTATIONS = 0.1; // the climber winch

    // =========================================================================
    //  OPERATOR INTERFACE
    // =========================================================================
    /** Driver station / controller wiring and driver-feel constants. */
    public static final class OperatorConstants {
        public static final int DRIVER_CONTROLLER_PORT = 0;   // Drives the chassis
        public static final int OPERATOR_CONTROLLER_PORT = 1; // Selects mechanism states

        // NOT LIVE, and not because it would be unsafe. These four are read in
        // RobotContainer's teleop poll, which is outside the subsystem layer this
        // template's tunables live in; wiring them up means putting tunables in
        // RobotContainer. They are exactly the kind of thing a driver wants to
        // adjust between matches, so this is a real gap and is called out as one.
        public static final double TRANSLATION_DEADBAND = 0.1; // Fraction of stick travel ignored near center
        public static final double ROTATION_DEADBAND = 0.1;

        // Scales driver input. 1.0 = full speed. TUNE UP as driver confidence grows.
        public static final double DRIVE_SPEED_SCALE = 0.5;     // 0-1 fraction of max linear speed
        public static final double ROTATION_SPEED_SCALE = 0.75; // 0-1 fraction of max angular rate
    }

    // =========================================================================
    //  SWERVE DRIVETRAIN  (AdvantageKit-native: GyroIO + ModuleIO)
    // =========================================================================
    /**
     * Everything the AKit-native swerve needs. The drivetrain is built from a
     * {@link frc.robot.subsystems.swerve.GyroIO} + four
     * {@link frc.robot.subsystems.swerve.ModuleIO}s (constructed in RobotContainer
     * by mode), so the whole drivetrain replays deterministically.
     *
     * ONE-LINE MOTOR SWITCH: set {@link Hardware#DRIVE_MOTOR} to change the drive
     * motors of all four modules; STEER_MOTOR is AUTO, so the steering follows.
     * The gear ratios, the wheel size, the current limits, and the odometry rate
     * below are AUTO and follow {@link Hardware#SWERVE_MODULE} and
     * {@link Hardware#MODULE_RATIO}. The CAN IDs, the encoder offsets, and the
     * gains carry over. The module inversions do not: after a change of motor
     * family (TalonFX to SPARK or back) the robot refuses to drive until they
     * are measured again. If they were pinned here, also paste the new lines and
     * deploy: typed values count before the file. See the per-module block.
     *
     * Take the module CAN IDs from CTRE Tuner X, and the gains from SysId. The
     * gains of Tuner X's Swerve Project Generator use other units: see the caution
     * at the gains below. The encoder offsets and inversions are measured on the
     * robot by the Calibrate swerve routine in Test mode.
     */
    public static final class SwerveConstants {

        /** The CTRE devices' CAN bus, built from {@link Hardware#CANIVORE_NAME}
         *  ("" is the roboRIO's bus). Every TalonFX, CANcoder, Pigeon 2, and CANdle
         *  is built on it, the mechanism TalonFXs included, so a named CANivore
         *  carries all of them. Edit {@link Hardware#CANIVORE_NAME}, not this line. */
        public static final CANBus CAN_BUS_HANDLE = new CANBus(Hardware.CANIVORE_NAME);
        // For Swerve.takeBackGyro. One loop never turns the robot farther than the first
        // number, so a bigger step is compared with the wheels. A gyro that restarts begins
        // near 0: as near as the second number.
        public static final double GYRO_STEP_DEG = 20.0; // FIXED
        public static final double GYRO_FRESH_START_DEG = 20.0; // TUNE
        public static final int PIGEON_ID = 1; // ADD/FIXED: a CAN ID is wiring; a dashboard must not move it

        // --- Geometry --- FIXED, every one of them.
        // These are measurements of a physical robot, and odometry is only as good
        // as they are. A wheel size typed into a dashboard produces a drivetrain
        // that reports distances it did not travel, and the mistake survives until
        // somebody re-measures a wheel - by which time the autos have been retuned
        // around the wrong number. Measure, edit here, redeploy.
        // AUTO uses the module's nominal wheel (4 in on an SDS MK4i), and the boot
        // log says so. Tread wears: measure a wheel and type its diameter here.
        public static final double WHEEL_DIAMETER_METERS = AUTO; // VERIFY/FIXED/AUTO (meters)
        // Distance between wheel contact patches (meters). VERIFY on your frame.
        public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(24.75); // VERIFY/FIXED left <-> right
        public static final double WHEEL_BASE_METERS = Units.inchesToMeters(24.75);  // VERIFY/FIXED front <-> back
        // Module locations from robot center: +X forward, +Y left (FL, FR, BL, BR).
        public static final Translation2d[] MODULE_TRANSLATIONS = {
            new Translation2d(WHEEL_BASE_METERS / 2.0, TRACK_WIDTH_METERS / 2.0),
            new Translation2d(WHEEL_BASE_METERS / 2.0, -TRACK_WIDTH_METERS / 2.0),
            new Translation2d(-WHEEL_BASE_METERS / 2.0, TRACK_WIDTH_METERS / 2.0),
            new Translation2d(-WHEEL_BASE_METERS / 2.0, -TRACK_WIDTH_METERS / 2.0)
        };
        public static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(MODULE_TRANSLATIONS);

        // --- Gearing (rotor rotations per output rotation). ---
        // FIXED. A gear ratio is a count of teeth. It cannot be "tuned" - if the
        // number is wrong the fix is to read the module's spec sheet, and every
        // gain, speed and odometry reading downstream of it is wrong until it is
        // right. Making it draggable only offers a faster way to be wrong.
        // AUTO takes both from Hardware.SWERVE_MODULE and Hardware.MODULE_RATIO
        // (an MK4i at L3+ is 5.357 and 150/7). Type them only for a CUSTOM module
        // or ratio, or for a module whose ratio the catalog has not confirmed. A
        // typed ratio more than 5% from the catalog's is reported with both.
        public static final double DRIVE_GEAR_RATIO = AUTO; // FIXED/AUTO
        public static final double TURN_GEAR_RATIO = AUTO;  // FIXED/AUTO

        // --- Speed ---
        // Free speed (m/s) at 12 V.
        // FIXED, and this one is easy to mistake for a knob. It is not a speed
        // limit, it is a statement of how fast this drivetrain CAN go: it scales
        // every commanded chassis speed and sizes what PathPlanner thinks is
        // achievable. Turning it down to slow a driver down changes the
        // arithmetic of every path instead: PathPlanner takes the difference to the free speed for
        // friction, and plans with the force that DRIVE_CURRENT_LIMIT leaves. With the shipped
        // drive motor and 90 A, autos get slower below about 85% of the free speed, and below about
        // 76% none runs at all. With 40 A that is 98% and 90%. The boot check warns.
        // DRIVE_SPEED_SCALE in OperatorConstants is the one that means "slower".
        // AUTO: the drive motor's free speed through the ratio and the wheel
        // (5.958 m/s for the shipped Kraken X60 on L3+ with a 4 in wheel, on
        // WPILib 2026's Kraken X60 curve). Type a number only if SysId measures
        // a different top speed; a typed number may not sit above the derived
        // free speed. The build writes the resolved value into settings.json
        // "maxDriveSpeed".
        public static final double MAX_LINEAR_SPEED_MPS = AUTO; // VERIFY/FIXED/AUTO

        // High-frequency odometry sample rate (Hz). Kraken modules feed the pose
        // estimator at this rate via PhoenixOdometryThread; NEO/sim run at the
        // 50 Hz main loop.
        // FIXED: the signal update rates it sets are applied to each device once,
        // at construction, so a live value would change the number without
        // changing the robot. It is also a property of the CAN bus you are on
        // rather than a behavior to dial in.
        // AUTO: 100 Hz on the roboRIO's CAN bus, 250 Hz on a CANivore, and the
        // main loop for SPARK modules.
        public static final double ODOMETRY_FREQUENCY_HZ = AUTO; // FIXED/AUTO

        // --- Closed-loop gains (TUNE via SysId) ---
        // ONE source of truth, in VOLTS and WHEEL RADIANS:
        //   DRIVE_kS (V), DRIVE_kV (V per wheel rad/s), DRIVE_kA (V per wheel rad/s^2),
        //   DRIVE_kP (V per wheel rad/s of error), TURN_kP/kD (V per wheel rad of error).
        // Each IO converts to its controller's native units: the Kraken IO multiplies
        // by 2*PI (its loop runs in wheel ROTATIONS via SensorToMechanismRatio); the
        // NEO IO divides by 12 V (voltage-compensated DUTY-CYCLE loop). SysId with
        // Module.getFFCharacterizationVelocity() reports directly in these units.
        // CAUTION: Tuner X's swerve generator emits ROTOR-rotation-referenced gains -
        // do NOT paste those here without converting.
        // All six are LIVE (see subsystems/swerve/Swerve.java for the labels and
        // the ranges the robot enforces): a gain is exactly the thing you want to
        // move while the wheels are turning, which is what live tuning is for.
        public static final double DRIVE_kS = 0.0;   // TUNE/LIVE
        // DRIVE_kV stays typed: a kV is a measurement, and the datasheet seed
        // (12 V over the free wheel speed, 0.1023 for the shipped hardware) is only
        // printed beside it at boot as information.
        public static final double DRIVE_kV = 0.102; // TUNE/LIVE ~= 12 V / (MAX_LINEAR_SPEED / WHEEL_RADIUS); VERIFY with SysId
        public static final double DRIVE_kA = 0.0;   // TUNE/LIVE
        public static final double DRIVE_kP = 0.016; // TUNE/LIVE
        public static final double TURN_kP = 15.9;   // TUNE/LIVE
        public static final double TURN_kD = 0.08;   // TUNE/LIVE

        // --- Drive SysId limits (Test mode) ---
        // The test runs only while its buttons are held, and it ends by itself at
        // the first of these two limits. The robot still rolls on a little while
        // it brakes, so keep at least 5 m clear in the direction it drives. More
        // voltage or distance gives SysId more data: raise these only when the
        // space is really there.
        public static final double SYSID_STEP_VOLTS = 4.0;    // TUNE dynamic test voltage
        public static final double SYSID_TIMEOUT_SEC = 4.0;   // TUNE longest test; the quasistatic one climbs 1 V each second
        public static final double SYSID_MAX_DISTANCE_METERS = 3.0; // TUNE wheel travel that ends the test

        // --- Current limits (amps) ---
        // LIVE, but frozen while the robot is ENABLED: a current limit is what
        // stands between a stalled module and a cooked motor, and lowering it
        // mid-push (or raising it mid-push) is a change to how hard the drivetrain
        // is allowed to shove. The edit is held and applied at the next disable.
        // AUTO takes the default for the motor that is fitted: a Kraken drive
        // runs a 90 A stator limit, a NEO a 60 A smart limit (a NEO sustained at
        // the Kraken's figure overheats), and a steer motor 40 A (20 A on a
        // NEO 550). The live range's ceiling follows the motor too. A typed number
        // wins, but one above the motor's ceiling fails the boot check.
        public static final double DRIVE_CURRENT_LIMIT = AUTO;       // TUNE/LIVE/AUTO amps
        public static final double TURN_STATOR_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps

        // --- Robot body (PathPlanner's model of the robot) ---
        // FIXED: a scale reading, two tape-measure readings, and a tread property.
        // The robot builds PathPlanner's RobotConfig from these in code, and the
        // build copies them into deploy/pathplanner/settings.json for the GUI.
        public static final double ROBOT_MASS_KG = 68.0;       // VERIFY/FIXED with battery and bumpers
        public static final double BUMPER_LENGTH_METERS = 0.85; // VERIFY/FIXED front to back, bumpers on
        public static final double BUMPER_WIDTH_METERS = 0.85;  // VERIFY/FIXED side to side, bumpers on
        public static final double WHEEL_COF = 1.1;             // VERIFY/FIXED tread on carpet
        // Moment of inertia about the vertical axis (kg m^2). AUTO is a box
        // estimate from the mass and bumpers (8.188 for the numbers above), and
        // the robot warns at boot until a measured number is typed here. Measure
        // it from CAD or SysId.
        public static final double ROBOT_MOI = AUTO; // VERIFY/FIXED/AUTO

        // --- Per-module hardware (ADD CAN IDs; offsets and inversions are measured) ---
        // encoderOffsetRotations: the CANcoder MagnetOffset (rotations). It is
        // ADDED to the raw reading, so a wheel pointed straight forward reads 0.
        // driveInverted, turnInverted: which way each motor is mounted.
        //
        // AUTO, all three: the robot measures them. Put it in Test mode,
        // leave it disabled, and press Next on /SwerveCalibration/Next: point the
        // wheels forward, turn each a quarter turn counterclockwise, point them
        // forward again, push the robot forward. The robot stores the result in
        // /home/lvuser/calibration/swerve-offsets.json (not in Preferences,
        // which any dashboard can write) and prints a paste-ready line per
        // module. Until a module has all three, the robot REFUSES TO DRIVE and
        // raises an alert naming it: a guessed zero or a guessed inversion is how
        // a steer motor ends up fighting its own encoder.
        //
        // A typed value wins over the file: paste the printed line, for example
        //   new ModuleConfig(2, 3, 4, 0.1234, false, true, "TALONFX")
        // to pin a module in source control (do this before an event, in case a
        // roboRIO is swapped). null for an inversion and AUTO for an offset
        // mean "measured". The last field is the motor family the inversions
        // were measured with ("TALONFX" or "SPARK"): pinned inversions apply
        // only while that family is fitted, so after a DRIVE_MOTOR or
        // STEER_MOTOR swap to the other family the robot refuses to drive until
        // they are measured again. new ModuleConfig(2, 3, 4, 0.1234) pins only
        // the offset, which does not depend on the motors.
        //
        // FIXED, all six fields. A CAN ID is which wire goes where; an inversion
        // is which way a motor is bolted in; an encoder offset is where a wheel
        // physically points when the code calls it zero. None of the three is a
        // behavior to dial in, and all three are values a robot must not be able
        // to disagree with its own code about. An offset nudged from a dashboard
        // silently re-defines "straight ahead" for one module, and the robot then
        // drives crabbed in a way that looks like a gain problem.
        public record ModuleConfig(int driveId, int turnId, int cancoderId,
                double encoderOffsetRotations, Boolean driveInverted, Boolean turnInverted, String motorFamily) {
            /** CAN IDs only: the offset and both inversions are measured (AUTO). */
            public ModuleConfig(int driveId, int turnId, int cancoderId) {
                this(driveId, turnId, cancoderId, AUTO, null, null, null);
            }

            /** CAN IDs and a typed encoder offset: both inversions are measured. */
            public ModuleConfig(int driveId, int turnId, int cancoderId, double encoderOffsetRotations) {
                this(driveId, turnId, cancoderId, encoderOffsetRotations, null, null, null);
            }
        }

        public static final ModuleConfig FRONT_LEFT  = new ModuleConfig(2, 3, 4);    // ADD; offset and inversions AUTO
        public static final ModuleConfig FRONT_RIGHT = new ModuleConfig(5, 6, 7);    // ADD; offset and inversions AUTO
        public static final ModuleConfig BACK_LEFT   = new ModuleConfig(8, 9, 10);   // ADD; offset and inversions AUTO
        public static final ModuleConfig BACK_RIGHT  = new ModuleConfig(11, 12, 13); // ADD; offset and inversions AUTO
        public static final ModuleConfig[] MODULE_CONFIGS = { FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT };
    }

    // =========================================================================
    //  AUTONOMOUS  (PathPlanner path-following feedback gains)
    // =========================================================================
    /**
     * The FEEDBACK half of path following. PathPlanner feeds forward the path's
     * own velocities/accelerations; these PIDs only correct the remaining error
     * between the estimated pose and the path.
     */
    public static final class AutoConstants {
        // How long autonomous is. It changes with the game: 20 s in 2026 (game manual, section 6.4,
        // https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm).
        public static final double AUTO_SECONDS = 20.0; // FIXED (the game decides it)

        // NOT LIVE, and this one is a genuine gap rather than a decision about
        // safety. PathPlanner's PPHolonomicDriveController takes its PIDConstants
        // once, in AutoBuilder.configure at construction, and exposes no way to
        // replace them afterwards. Publishing a live knob that silently did
        // nothing would be worse than not having one. Tune these the old way:
        // edit, redeploy, re-run the Swerve Tests autos.
        public static final double TRANSLATION_kP = 5.0; // TUNE (m/s per meter of error)
        public static final double TRANSLATION_kI = 0.0; // what it adds comes on top of MAX_PATH_CORRECTION_MPS
        public static final double TRANSLATION_kD = 0.0;

        public static final double ROTATION_kP = 5.0;    // TUNE (rad/s per radian of error)
        public static final double ROTATION_kI = 0.0;
        public static final double ROTATION_kD = 0.0;

        // The auto does not run when the AprilTags put the robot farther than this
        // from the start of its first path: the wrong auto or alliance is selected,
        // or the robot is in the wrong place. Path following would otherwise drive
        // that whole distance. 1 m leaves room for sloppy placement. The auto does not
        // run either when two of its paths are farther apart than this (see PathJoins).
        // How it fits with the other distances: see "Gross-outlier gate" in VisionConstants.
        public static final double MAX_START_ERROR_METERS = 1.0; // TUNE

        // How fast the robot goes back to its path when it is beside it, for example
        // after a collision. This comes on top of the speed of the path. Without it the
        // speed is TRANSLATION_kP times the distance, which is full speed from about
        // 1.2 m on. With a kP of 5, an error of up to 0.3 m is corrected as if there
        // were no limit.
        public static final double MAX_PATH_CORRECTION_MPS = 1.5; // TUNE
    }

    // =========================================================================
    //  ELEVATOR  (example: dual Kraken X60, Motion Magic position in inches)
    // =========================================================================
    /**
     * A cascade/continuous elevator: two Kraken X60 (TalonFX), right follows
     * left. Demonstrates the Phoenix 6 position pattern for a LINEAR mechanism:
     * Motion Magic with static gravity compensation (Elevator_Static), a
     * hardware follower, and inch<->rotation conversion.
     */
    public static final class ElevatorConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int LEADER_ID = 14;   // Kraken X60  ADD/FIXED (wiring)
        public static final int FOLLOWER_ID = 15; // Kraken X60  ADD/FIXED (wiring)

        // FIXED. Which way a motor turns is a mechanical fact, and a live toggle
        // for it is a switch labeled "drive the carriage into the top of its
        // travel at full Motion Magic speed".
        public static final boolean LEADER_INVERTED = false;      // VERIFY/FIXED: positive output must raise the carriage
        // With SPARKs, nobody has tried yet which way an opposed follower counts on a real robot. Check it
        // by hand before the first enable: robot DISABLED, elevator down, lift the carriage about 1 in and
        // hold it. Elevator/PositionInches and Elevator/FollowerPositionInches must both rise by about 1.
        // The first or both fall: change LEADER_INVERTED. Only the second falls: change this one. Then test
        // again. README, "Known limits", says what else to look at with SPARKs, and when to tell us.
        public static final boolean FOLLOWER_OPPOSES_LEADER = false; // VERIFY/FIXED: true if the follower spins opposite

        // TWO current limits, and they protect different things. THIS IS THE
        // REFERENCE COMMENT - the other mechanisms just point back here.
        //
        // SUPPLY current is what the mechanism pulls from the battery, so the
        // supply limit protects the battery and the 40 A breaker on that branch.
        // STATOR current is what flows in the motor windings, so the stator limit
        // is what protects the motor and gearbox from torque - and it is the only
        // one that binds when something jams.
        //
        // Why the supply limit alone does not save a stalled motor: at a blocked
        // rotor there is no back-EMF, so stator current is set by duty cycle and
        // winding resistance alone, and supply current is roughly stator current
        // times duty cycle. The controller lowers duty until SUPPLY hits its cap,
        // which means stator settles far higher. A Kraken (about 0.025 ohm)
        // holding 0.12 duty draws 12 * 0.12 / 0.025 = about 58 A of stator while
        // the battery only sees about 7 A - nowhere near a 40 A supply cap, so
        // that cap never intervenes and the motor cooks. The stator limit is what
        // stops it, and a jammed mechanism then pins at exactly that number.
        //
        // Set the stator limit ABOVE the biggest honest working current and BELOW
        // what the motor can survive for a few seconds. Set it, then leave it.
        //
        // ON A NEO: a Spark MAX has one "smart current limit" and it already acts
        // on motor current, so it is doing the stator limit's job. That is why
        // the XxxIONeo classes set only one number and the XxxIOTalonFX classes
        // set two. The one number is SUPPLY_CURRENT_LIMIT (the field the boot
        // check holds to the motor's ceiling); a SPARK ignores the stator field.
        // LIVE, and frozen while enabled (frc.robot.hardware.LiveRanges holds the ranges).
        // AUTO is the fitted motor's default: 40 A supply and 60 A stator on a
        // Kraken, a 40 A smart limit on a NEO, 20 A on a NEO 550. Type a number
        // to override it; one above the motor's ceiling fails the boot check.
        public static final double SUPPLY_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps
        public static final double STATOR_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps

        // Motor rotor rotations per one DRUM rotation. VERIFY from the gearbox.
        // FIXED, along with the two rigging numbers under it: they convert motor
        // turns into inches of carriage. Get one wrong from a dashboard and every
        // height on the robot means a different distance than the code thinks,
        // including the soft limit that stops the carriage hitting the top.
        public static final double GEAR_RATIO = 45.0; // VERIFY/FIXED (rotor rot per drum rot)
        // Carriage inches of travel per DRUM rotation: drum circumference times
        // the cascade/rigging multiplier. VERIFY against a tape measure.
        public static final double DRUM_CIRCUMFERENCE_INCHES = 5.5; // VERIFY/FIXED
        public static final double STAGE_MULTIPLIER = 2.0;          // VERIFY/FIXED (cascade rigging)
        public static final double INCHES_PER_DRUM_ROTATION = DRUM_CIRCUMFERENCE_INCHES * STAGE_MULTIPLIER;

        // Motion Magic profile (inches, inches/sec, inches/sec^2).
        // Typed, not derived: tuning suggests these. The carriage's free speed
        // (the motor's free speed through GEAR_RATIO and INCHES_PER_DRUM_ROTATION)
        // is 24.4 in/s for a Kraken at 45:1, so the shipped 20 in/s cruise sits
        // under it. A cruise above the free speed cannot be reached, and the boot
        // check warns about it. The [Hardware] boot lines print the free speed.
        public static final double MAX_VELOCITY = 20.0;     // TUNE/LIVE (cruise)
        public static final double MAX_ACCELERATION = 40.0; // TUNE/LIVE

        // PID + feedforward (Phoenix 6 slot 0; error in DRUM ROTATIONS, output volts).
        // All LIVE and all safe while enabled - a gain you cannot change while the
        // mechanism is moving is a gain you cannot tune.
        public static final double kP = 6.0;  // TUNE/LIVE
        public static final double kI = 0.0;  // TUNE/LIVE
        public static final double kD = 0.0;  // TUNE/LIVE: add if it oscillates
        public static final double kS = 0.0;  // TUNE/LIVE: volts to just start motion
        // Typed, never AUTO: a kV is a measurement. The boot log prints the
        // datasheet seed beside it as information (12 V over the drum's free
        // speed, 5.4 for a Kraken at 45:1). Type the SysId value here.
        public static final double kV = 0.0;  // TUNE/LIVE: volts per drum rotation/sec
        public static final double kG = 0.3;  // TUNE/LIVE: constant volts to hold against gravity (Elevator_Static)

        // LIVE, and frozen while enabled: a soft limit is the thing that stops the
        // carriage reaching the top of its travel, so it must not move under a
        // carriage that is already on its way there.
        public static final double MIN_POSITION = 0.0;  // TUNE/LIVE Reverse soft limit (in); zeroed on init
        public static final double MAX_POSITION = 40.0; // TUNE/LIVE Forward soft limit (in)  VERIFY
        public static final double ALLOWED_ERROR = 0.5; // TUNE/LIVE "At target" threshold (in)
        // REV MAXMotion profile-REGENERATION tolerance (NEO only). This is NOT a
        // settling deadband: it is how far tracking may lag the profile before
        // MAXMotion regenerates it. Feeding the tight ALLOWED_ERROR here throttled
        // the mechanism to a few percent of cruise speed. Keep it LOOSE. TUNE.
        public static final double MAXMOTION_PROFILE_TOLERANCE = 5.0; // TUNE/LIVE in
        // "At target" also requires being SLOW - without this the flag latches
        // true while swinging through the target mid-profile.
        public static final double AT_TARGET_MAX_VELOCITY = 2.0; // TUNE/LIVE in/s
        // Leader/follower height disagreement that indicates belt slip / binding.
        public static final double SYNC_TOLERANCE_INCHES = 1.0; // TUNE/LIVE

        // SysId limits (Test mode): hold-to-run, and it ends by itself at the first
        // of these. The soft limits above stay active too. Start near the middle of
        // the travel so there is room both ways.
        public static final double SYSID_STEP_VOLTS = 3.0;  // TUNE dynamic test voltage
        public static final double SYSID_TIMEOUT_SEC = 4.0; // TUNE longest test
        public static final double SYSID_MAX_TRAVEL_INCHES = 15.0; // TUNE carriage travel that ends the test

        // Near-zero: the operator stick is already deadbanded AND rescaled by
        // RobotContainer, so a second full-size deadband here would ignore small
        // deliberate inputs (and break the capture-on-release latch timing).
        // NOT LIVE: this one exists to make the capture-on-release latch work, and
        // a person dragging it would be tuning an interaction with RobotContainer's
        // deadband rather than anything they can see the robot do.
        public static final double MANUAL_DEADBAND = 0.02;
        public static final double MANUAL_SPEED_LIMIT = 0.3; // TUNE/LIVE Max duty cycle in manual mode

        // Preset heights (inches). Generic names - rename for your game. ADD real
        // values. All four are LIVE, frozen while enabled (a new number waits
        // for the next disable): "the high goal is two inches too low" is the
        // single most common thing a team discovers at an event, and it should not
        // need a laptop, a rebuild and a redeploy between matches.
        public enum Preset {
            STOWED(0.0), LOW(8.0), MID(20.0), HIGH(38.0);
            private final double inches;
            Preset(double inches) { this.inches = inches; }
            public double inches() { return inches; }
        }

        // NOT LIVE: sim fidelity only. It changes nothing on a real robot, and on
        // a laptop it is a number you edit while looking at the code anyway.
        public static final double SIM_CARRIAGE_MASS_KG = 6.0; // Estimate - sim fidelity only
    }

    // =========================================================================
    //  ARM  (example: single Kraken X60, Motion Magic angle + cosine gravity)
    // =========================================================================
    /**
     * A single-jointed arm: one Kraken X60 with Motion Magic and cosine gravity
     * compensation. Demonstrates the Phoenix 6 position pattern for a ROTATIONAL
     * mechanism. The rotor sensor is scaled by the gear ratio
     * (SensorToMechanismRatio) and seeded to a known angle at boot.
     */
    public static final class ArmConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int MOTOR_ID = 16; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean INVERTED = false; // VERIFY/FIXED: positive output must raise the arm
        // Supply protects the battery, stator protects the motor when the arm
        // runs into a hard stop - see ElevatorConstants for the arithmetic.
        // Both LIVE, both frozen while enabled. AUTO is the fitted motor's
        // default (see ElevatorConstants).
        public static final double SUPPLY_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps
        public static final double STATOR_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps

        // FIXED: teeth, not behavior. Also the scale factor the encoder reads
        // through, so a wrong value moves the arm's whole angle coordinate system.
        public static final double GEAR_RATIO = 60.0; // VERIFY/FIXED (rotor rot per arm rot)

        // Typed, not derived: tuning suggests these (free speed 600 deg/s for a
        // Kraken at 60:1; the boot check warns about a cruise above it).
        public static final double MAX_VELOCITY = 180.0;     // TUNE/LIVE (deg/s)
        public static final double MAX_ACCELERATION = 360.0; // TUNE/LIVE (deg/s^2)

        // PID + gravity (Phoenix 6 slot 0; error in mechanism rotations, output volts).
        // All LIVE; see Arm.java for what each one does in English.
        public static final double kP = 40.0; // TUNE/LIVE (~0.11 V/deg)
        public static final double kI = 0.0;  // TUNE/LIVE
        public static final double kD = 0.0;  // TUNE/LIVE
        public static final double kS = 0.0;  // TUNE/LIVE
        public static final double kV = 0.0;  // TUNE/LIVE (typed; seed 7.2 for a Kraken at 60:1, see ElevatorConstants.kV)
        // Arm_Cosine gravity: applied as kG*cos(angle from horizontal). Only
        // correct when 0 deg = arm horizontal (see START_ANGLE); else leave 0.
        public static final double kG = 0.0;  // TUNE/LIVE

        // The arm is seeded to START_ANGLE at boot (assumes it rests on a known
        // hard stop). Measure angles from HORIZONTAL for cosine gravity to work,
        // OR set COSINE_OFFSET_DEG so (angle + offset) == 0 when the arm is
        // horizontal - the gravity model uses kG*cos(angle + offset).
        //
        // START_ANGLE and COSINE_OFFSET_DEG are FIXED. START_ANGLE is the arm's
        // mechanism ZERO: it defines what every other angle in this block means,
        // and moving it from a dashboard re-labels the soft limits, the presets
        // and the gravity model all at once, without moving the arm. The next
        // stow then drives into the hard stop and nobody can say why.
        // CHANGE IT ONLY TOGETHER WITH A POWER CYCLE: deploy, put the arm in its start
        // position, and turn the robot off and on. The motor controller still counts from
        // the old number, so until then the arm stays off. The same goes for GEAR_RATIO,
        // INVERTED, MOTOR_ID, and MOTOR, here and in every mechanism that counts a position.
        public static final double START_ANGLE = 0.0;  // VERIFY/FIXED: resting angle at power-on (deg)
        public static final double COSINE_OFFSET_DEG = 0.0; // VERIFY/FIXED (see above; Phoenix limit: within (-90, 90) deg)
        // LIVE, frozen while enabled: these are the arm's hard stops in software.
        public static final double MIN_ANGLE = 0.0;    // TUNE/LIVE Reverse soft limit (deg)  VERIFY
        public static final double MAX_ANGLE = 110.0;  // TUNE/LIVE Forward soft limit (deg)  VERIFY
        public static final double ALLOWED_ERROR = 2.0; // TUNE/LIVE (deg)
        public static final double AT_TARGET_MAX_VELOCITY = 10.0; // TUNE/LIVE deg/s ("at target" must also be slow)
        // REV MAXMotion profile-REGENERATION tolerance (NEO only) - a loose lag
        // bound, NOT the at-target deadband (see ElevatorConstants). TUNE/LIVE.
        public static final double MAXMOTION_PROFILE_TOLERANCE = 30.0; // deg

        // NOT LIVE (see ElevatorConstants.MANUAL_DEADBAND).
        public static final double MANUAL_DEADBAND = 0.02; // input pre-deadbanded by RobotContainer
        public static final double MANUAL_SPEED_LIMIT = 0.15; // TUNE/LIVE

        // Preset angles (degrees). Generic - rename for your game. ADD real
        // values. All three are LIVE, frozen while enabled - see ElevatorConstants.Preset.
        public enum Preset {
            STOWED(0.0), INTAKE(15.0), SCORE(90.0);
            private final double degrees;
            Preset(double degrees) { this.degrees = degrees; }
            public double degrees() { return degrees; }
        }

        // NOT LIVE: sim fidelity only, and read once when the sim plant is built.
        public static final double SIM_ARM_LENGTH_METERS = 0.4;   // Estimate
        public static final double SIM_ARM_MASS_KG = 4.0;         // Estimate
        public static final boolean SIM_SIMULATE_GRAVITY = false; // Enable once START_ANGLE/kG use the horizontal convention
    }

    // =========================================================================
    //  WRIST  (example: single Kraken X60 - the end-effector pitch joint)
    // =========================================================================
    /**
     * A wrist is the small pivot at the end of an arm/elevator that sets an end
     * effector's pitch. Mechanically it is the same control problem as {@link
     * ArmConstants} (a Motion Magic position axis with cosine gravity) - it is
     * included as its own subsystem because arm + wrist is one of the most common
     * 2025+ layouts, and coordinating the two is a good state-machine example.
     */
    public static final class WristConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int MOTOR_ID = 25; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean INVERTED = false; // VERIFY/FIXED: positive output raises the wrist
        // See ElevatorConstants for why both limits exist. LIVE, frozen while enabled.
        // Typed below the motor default on purpose: a wrist is small.
        public static final double SUPPLY_CURRENT_LIMIT = 30; // TUNE/LIVE amps
        public static final double STATOR_CURRENT_LIMIT = 40; // TUNE/LIVE amps

        public static final double GEAR_RATIO = 40.0; // VERIFY/FIXED (rotor rot per wrist rot)

        // Typed, not derived: tuning suggests these (free speed 900 deg/s for a
        // Kraken at 40:1; the boot check warns about a cruise above it).
        public static final double MAX_VELOCITY = 300.0;     // TUNE/LIVE (deg/s)
        public static final double MAX_ACCELERATION = 600.0; // TUNE/LIVE (deg/s^2)

        public static final double kP = 30.0; // TUNE/LIVE
        public static final double kI = 0.0;  // TUNE/LIVE
        public static final double kD = 0.0;  // TUNE/LIVE
        public static final double kS = 0.0;  // TUNE/LIVE
        public static final double kV = 0.0;  // TUNE/LIVE (typed; seed 4.8 for a Kraken at 40:1, see ElevatorConstants.kV)
        public static final double kG = 0.0;  // TUNE/LIVE (Arm_Cosine; needs 0 deg = horizontal)

        // FIXED, for the same reason as ArmConstants.START_ANGLE: this pair
        // defines what every wrist angle means.
        // Changing it needs a power cycle, see ArmConstants.START_ANGLE.
        public static final double START_ANGLE = 0.0; // VERIFY/FIXED: resting angle at power-on (deg)
        public static final double COSINE_OFFSET_DEG = 0.0; // VERIFY/FIXED: (angle+offset)==0 when horizontal; Phoenix limit (-90, 90) deg
        public static final double MIN_ANGLE = -90.0;  // TUNE/LIVE Reverse soft limit (deg)  VERIFY
        public static final double MAX_ANGLE = 90.0;   // TUNE/LIVE Forward soft limit (deg)  VERIFY
        public static final double ALLOWED_ERROR = 2.0; // TUNE/LIVE
        public static final double AT_TARGET_MAX_VELOCITY = 10.0; // TUNE/LIVE deg/s
        // REV MAXMotion profile-REGENERATION tolerance (NEO only; see ElevatorConstants). TUNE/LIVE.
        public static final double MAXMOTION_PROFILE_TOLERANCE = 30.0; // deg

        // NOT LIVE (see ElevatorConstants.MANUAL_DEADBAND).
        public static final double MANUAL_DEADBAND = 0.02; // input pre-deadbanded by RobotContainer
        public static final double MANUAL_SPEED_LIMIT = 0.15; // TUNE/LIVE

        // LIVE, frozen while enabled - see ElevatorConstants.Preset.
        public enum Preset {
            STOWED(0.0), INTAKE(-45.0), SCORE(45.0);
            private final double degrees;
            Preset(double degrees) { this.degrees = degrees; }
            public double degrees() { return degrees; }
        }

        // NOT LIVE: sim fidelity only.
        public static final double SIM_ARM_LENGTH_METERS = 0.2; // Estimate
        public static final double SIM_ARM_MASS_KG = 1.5;       // Estimate
        public static final boolean SIM_SIMULATE_GRAVITY = false;
    }

    // =========================================================================
    //  END EFFECTOR  (example: a roller claw / gripper - Kraken X60)
    // =========================================================================
    /**
     * A roller "claw"/gripper/end effector: a single roller that grabs and
     * releases a game piece by spinning in/out and holding light pressure. This
     * is the manipulator at the tip of an arm/wrist. Detection of a captured
     * piece is intentionally NOT owned here - wire a sensor from the sensor
     * catalog ({@link frc.robot.Sensors}) into the {@link frc.robot.Superstructure}.
     */
    public static final class EndEffectorConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int MOTOR_ID = 26; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean INVERTED = false; // VERIFY/FIXED: positive output intakes
        // The stator limit is the one that matters here: a claw holding a piece
        // is a stalled motor by definition. See ElevatorConstants.
        // LIVE, frozen while enabled - this is the number a gripper squeezes at.
        public static final double SUPPLY_CURRENT_LIMIT = 30; // TUNE/LIVE amps
        public static final double STATOR_CURRENT_LIMIT = 40; // TUNE/LIVE amps

        // All three LIVE: "grab harder", "hold lighter", "spit it out faster" are
        // things a drive team asks for between matches.
        public static final double INTAKE_SPEED = 0.8;  // TUNE/LIVE duty cycle (grab)
        public static final double HOLD_SPEED = 0.08;   // TUNE/LIVE light pressure to keep a piece
        public static final double SCORE_SPEED = -0.8;  // TUNE/LIVE release / score
    }

    // =========================================================================
    //  TURRET  (example: single Kraken X60 aiming rotation, limited travel)
    // =========================================================================
    /**
     * A limited-travel turret: one Kraken X60 with a plain position hold
     * (PositionVoltage) and soft limits, no gravity (vertical axis). Angle 0 =
     * pointing straight ahead, positive = counter-clockwise (VERIFY). The
     * {@link frc.robot.util.AimingCalculator} computes the aim angle for the
     * turret from odometry (shoot-on-move); see {@link ShooterConstants}.
     */
    public static final class TurretConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int MOTOR_ID = 17; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean INVERTED = false; // VERIFY/FIXED: positive output must rotate CCW
        // A turret that reaches its wire-wrap hard stop stalls against it until
        // someone notices. See ElevatorConstants for why the stator limit is the
        // one that stops that. LIVE, frozen while enabled.
        public static final double SUPPLY_CURRENT_LIMIT = 30; // TUNE/LIVE amps
        public static final double STATOR_CURRENT_LIMIT = 40; // TUNE/LIVE amps

        public static final double GEAR_RATIO = 20.0; // VERIFY/FIXED (rotor rot per turret rot)

        public static final double kP = 20.0; // TUNE/LIVE
        public static final double kI = 0.0;  // TUNE/LIVE
        public static final double kD = 0.2;  // TUNE/LIVE
        public static final double kS = 0.0;  // TUNE/LIVE
        // Volts per turret rotation/sec, 2.4 for a Kraken at 20:1 (the boot report prints yours).
        // It ships with this number and not 0, because kP alone leaves the turret behind the
        // target while the robot drives, and SHOOT then holds the piece.
        public static final double kV = 2.4;  // TUNE/LIVE (typed, see ElevatorConstants.kV)

        // LIVE, frozen while enabled. These are the wire wrap: the turret refuses
        // to aim past them, and the shot gate refuses to fire a shot that was
        // trimmed by them (Turret.isTargetClamped). Widening them while the turret
        // is spinning is how a wiring harness gets torn out.
        public static final double MIN_ANGLE = -180.0; // TUNE/LIVE VERIFY (keep inside wire-wrap / hard stops)
        public static final double MAX_ANGLE = 180.0;  // TUNE/LIVE VERIFY
        public static final double ALLOWED_ERROR = 1.5; // TUNE/LIVE (deg)
        public static final double AT_TARGET_MAX_VELOCITY = 15.0; // TUNE/LIVE deg/s ("at target" must also be slow)
        // An aim that moves faster than this is a jump to a new aim, and the robot
        // holds the piece until the turret has arrived there.
        public static final double MAX_TRACKING_RATE = 120.0; // TUNE (deg/s)

        // NOT LIVE: the stick deadband is a controller property, not a robot one.
        public static final double MANUAL_DEADBAND = 0.1;
        public static final double MANUAL_SPEED_LIMIT = 0.2; // TUNE/LIVE

        // NOT LIVE: sim fidelity only.
        public static final double SIM_MOI_KG_M2 = 0.02; // Estimate
    }

    // =========================================================================
    //  SHOOTER  (example: dual Kraken X60 flywheels, velocity control)
    // =========================================================================
    /**
     * A two-wheel shooter: top and bottom Kraken X60 flywheels held at a target
     * surface speed with VelocityVoltage. Demonstrates closed-loop VELOCITY
     * control (kV/kS feedforward + light kP).
     *
     * SHOOT-ON-MOVE: the {@link frc.robot.util.AimingCalculator} turns the robot
     * pose + field velocity/acceleration + a 3D target into a turret angle, a
     * flywheel speed, and a launch angle, compensating for projectile flight
     * time. The lookup tables below map horizontal distance to those outputs -
     * populate them from test shots. This math is GENERIC; the target position
     * is a game-specific INPUT (see {@link #TARGET_POSITION}).
     */
    public static final class ShooterConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int TOP_ID = 18;    // Kraken X60  ADD/FIXED (wiring)
        public static final int BOTTOM_ID = 19; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean TOP_INVERTED = false;   // VERIFY/FIXED: positive output must EJECT
        public static final boolean BOTTOM_INVERTED = true;  // VERIFY/FIXED (usually opposite the top)
        // See ElevatorConstants for why both limits exist. The flywheel's stator
        // limit is generous because every ball knocks the wheel down and the
        // recovery is a short, hard current pull that should not be throttled.
        //
        // If recovery is still slow after tuning, the next thing to reach for is
        // a Phoenix 6 BURST supply limit (SupplyCurrentLowerLimit +
        // SupplyCurrentLowerTime): a high supply cap for a few tenths of a second
        // at a time, falling back to a safe steady value. It is left out here
        // because it is two more numbers to explain and the stator limit is what
        // actually protects the motor.
        // LIVE, frozen while enabled. The supply limit is AUTO (the fitted
        // motor's default, see ElevatorConstants); the stator limit is typed
        // above the default on purpose.
        public static final double SUPPLY_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps
        public static final double STATOR_CURRENT_LIMIT = 80;   // TUNE/LIVE amps

        public static final double GEAR_RATIO = 1.0; // VERIFY/FIXED (rotor rot per wheel rot; 1.0 = direct)

        // PID + feedforward (Phoenix 6 slot 0; velocity in rotations/sec).
        // All LIVE - Shooter.java is the worked example for the whole protocol.
        public static final double kP = 0.1;  // TUNE/LIVE
        public static final double kI = 0.0;  // TUNE/LIVE
        public static final double kD = 0.0;  // TUNE/LIVE
        public static final double kS = 0.0;  // TUNE/LIVE
        public static final double kV = 0.12; // TUNE/LIVE (volts per rotation/sec; seed 0.12 for a direct Kraken)

        // Speed the flywheel holds while the robot is carrying a piece it intends
        // to shoot (the HOLD state). Spinning all the way down between cycles is
        // the most expensive habit a shooter can have: the wheel then has to
        // climb from 0 to full before the FIRST ball of the next volley, which
        // takes far longer than recovering from a single shot. Idling a little
        // below the slowest speed any real shot asks for costs almost nothing and
        // makes the first ball of a cycle as good as the fifth.
        // Set to 0 if your robot has no shooter, or if the noise is unwelcome.
        public static final double IDLE_RPS = 20.0; // TUNE/LIVE (just under your slowest table row)

        // "Ready to fire" window, in rotations/sec BELOW the target. Deliberately
        // one-sided: a wheel still climbing throws SHORT and misses, while a
        // wheel slightly fast throws long into a target with real depth. Allowing
        // a generous overspeed stops the gate stalling on the small overshoot
        // that follows every recovery.
        public static final double AT_SPEED_TOLERANCE_RPS = 2.0; // TUNE/LIVE
        public static final double AT_SPEED_OVERSPEED_ALLOWANCE_RPS = 6.0; // TUNE/LIVE

        // How long "at speed" must hold before the gate changes state, in EITHER
        // direction (the Shooter uses a both-edges debounce).
        //   Rising  - a single in-window sample during spin-up must not release a ball.
        //   Falling - feeding a ball is what dips the wheel, so without this the
        //             act of firing slams its own gate shut, the feeder stops,
        //             the wheel recovers, the gate reopens. That stutter is the
        //             difference between a burst rate and a sustained rate.
        // Raise it if your wheel dips for longer than this when a ball passes
        // through; lower it if a genuine long under-speed keeps feeding balls.
        // A very heavy wheel may want different rise and fall times - that needs
        // two Debouncers instead of one, which is not worth it until measured.
        public static final double AT_SPEED_DEBOUNCE_SEC = 0.06; // TUNE/LIVE (3 loops)

        // Solve->release latency for shoot-on-move: robot acceleration projects
        // the release velocity this far ahead (indexer feed + one control cycle).
        // NOT LIVE: it is read inside the Superstructure's aiming solve, which is
        // not one of the mechanism subsystems.
        public static final double RELEASE_LATENCY_SEC = 0.05; // TUNE

        // Smoothing time constant for the field-acceleration estimate that feeds
        // the shoot-on-move solver. Acceleration is formed by differencing two
        // wheel-derived velocity samples 20 ms apart, which is mostly noise, and
        // an aim that follows noise wanders. This is a single-pole low pass:
        // bigger = smoother but slower to notice a real change in acceleration.
        // (A team that needs acceleration to be genuinely good should build a
        // velocity estimator that leads with the IMU and corrects with the wheels
        // and vision. That is a whole subsystem, not a constant.)
        public static final double ACCEL_FILTER_TIME_CONSTANT_SEC = 0.1; // TUNE

        public static final double SIM_MOI_KG_M2 = 0.004; // Estimate (per flywheel); NOT LIVE (sim only)

        // --- Shoot-on-move geometry / lookup inputs ---
        // FIXED. The launch point is a CAD measurement of where the ball leaves
        // the robot, not a knob: it is used to work out where the shot starts
        // from and how much velocity chassis rotation adds. If shots are drifting
        // to one side, the fix is to measure this properly once - a live nudge
        // here would compensate for a mis-measurement by lying about the geometry,
        // and the lie changes sign the moment the robot spins the other way.
        // Launch point offset from robot center: +X forward, +Y left, Z above floor (meters).
        public static final double LAUNCH_FORWARD_OFFSET_METERS = 0.0;  // ADD (measure from CAD)
        public static final double LAUNCH_LEFT_OFFSET_METERS = 0.0;     // ADD
        public static final double LAUNCH_HEIGHT_METERS = 0.5;          // ADD

        // The 3D field position to shoot at (meters), in the BLUE-alliance frame -
        // the Superstructure flips it for red via AllianceFlipUtil. GAME-SPECIFIC
        // INPUT; the solver math is generic. ADD your target (e.g. from the AprilTag layout).
        public static final Translation3d TARGET_POSITION = new Translation3d(0.0, 0.0, 2.0); // ADD

        // Lookup tables: {horizontalDistanceMeters, value}. Populate from test
        // shots. TUNE - these placeholders are shaped, not measured.
        //
        // NOT LIVE, and this is a considered no rather than an oversight. A table
        // is a shape, not a number: the useful edit is "add a row at 7 m" or
        // "raise the 3.5 m row", and neither fits a slider. What a team actually
        // needs at an event is the Shooter/TrimRps knob, which shifts EVERY row at
        // once and is live; the snapshot then tells you what to fold back into the
        // rows here. A per-row live table is worth building the day somebody has a
        // client that can draw one.
        public static final double[][] DISTANCE_TO_FLYWHEEL_RPS = {
            {1.5, 30.0}, {2.5, 33.0}, {3.5, 37.0}, {4.5, 42.0}, {6.0, 50.0}
        };
        public static final double[][] DISTANCE_TO_LAUNCH_ANGLE_DEG = {
            {1.5, 60.0}, {2.5, 52.0}, {3.5, 47.0}, {4.5, 44.0}, {6.0, 43.0}
        };
        public static final double[][] DISTANCE_TO_FLIGHT_TIME_SEC = {
            {1.5, 0.55}, {2.5, 0.70}, {3.5, 0.85}, {4.5, 1.00}, {6.0, 1.25}
        };
    }

    // =========================================================================
    //  INTAKE  (example: Kraken X60 pivot + Kraken X60 roller)
    // =========================================================================
    /**
     * A deploy-and-roll intake: a Motion Magic pivot (deploy/retract) plus a
     * duty-cycle roller. Game-piece detection is NOT owned here, and no
     * sensor is wired in: {@link frc.robot.Sensors} shows how to add one to the
     * {@link frc.robot.Superstructure}.
     */
    public static final class IntakeConstants {
        public static final Motor PIVOT_MOTOR = Hardware.MECHANISM_MOTOR;  // FIXED: type a motor here if this one differs
        public static final Motor ROLLER_MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: must be the same family as PIVOT_MOTOR (one intake IO)
        public static final int PIVOT_ID = 20;  // Kraken X60  ADD/FIXED (wiring)
        public static final int ROLLER_ID = 21; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean PIVOT_INVERTED = false;  // VERIFY/FIXED: positive output must DEPLOY (down)
        public static final boolean ROLLER_INVERTED = false; // VERIFY/FIXED: positive output must INTAKE
        // See ElevatorConstants for why both limits exist. The pivot's stator
        // limit is generous because it has to break the arm free of its hard
        // stop; the roller's is the number a jammed roller pins at (on a SPARK
        // the supply field, its one smart limit), which is why
        // ROLLER_STALL_CURRENT_AMPS below is derived from it.
        // All four LIVE, all four frozen while enabled. AUTO is the fitted
        // motor's default (see ElevatorConstants); the pivot's supply limit is
        // typed below it on purpose.
        public static final double PIVOT_SUPPLY_CURRENT_LIMIT = 30;    // TUNE/LIVE amps
        public static final double PIVOT_STATOR_CURRENT_LIMIT = AUTO;  // TUNE/LIVE/AUTO amps
        public static final double ROLLER_SUPPLY_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps
        public static final double ROLLER_STATOR_CURRENT_LIMIT = AUTO; // TUNE/LIVE/AUTO amps

        public static final double PIVOT_GEAR_RATIO = 30.0; // VERIFY/FIXED (rotor rot per pivot rot)

        // Typed, not derived: tuning suggests these (free speed 1200 deg/s for a
        // Kraken at 30:1; the boot check warns about a cruise above it).
        public static final double PIVOT_MAX_VELOCITY = 360.0;     // TUNE/LIVE (deg/s)
        public static final double PIVOT_MAX_ACCELERATION = 720.0; // TUNE/LIVE (deg/s^2)

        public static final double PIVOT_kP = 30.0; // TUNE/LIVE
        public static final double PIVOT_kI = 0.0;  // TUNE/LIVE
        public static final double PIVOT_kD = 0.0;  // TUNE/LIVE
        public static final double PIVOT_kG = 0.0;  // TUNE/LIVE (Arm_Cosine; needs horizontal-zero convention)

        // FIXED: the pivot's mechanism zero and its gravity reference. See
        // ArmConstants.START_ANGLE for what moving one of these costs.
        // Changing it needs a power cycle, see ArmConstants.START_ANGLE.
        public static final double PIVOT_START_ANGLE = 0.0; // VERIFY/FIXED: resting angle at power-on (deg)
        public static final double PIVOT_COSINE_OFFSET_DEG = 0.0; // VERIFY/FIXED: (angle+offset)==0 when horizontal; Phoenix limit (-90, 90) deg
        // LIVE, frozen while enabled: "it does not drop far enough to reach the floor" is a between-match
        // adjustment, not a redeploy.
        public static final double PIVOT_RETRACTED = 0.0;   // TUNE/LIVE Stowed (deg)
        public static final double PIVOT_DEPLOYED = 100.0;  // TUNE/LIVE Down for pickup (deg)  VERIFY
        // LIVE, frozen while enabled (soft limits).
        public static final double PIVOT_MIN_ANGLE = 0.0;   // TUNE/LIVE Reverse soft limit  VERIFY
        public static final double PIVOT_MAX_ANGLE = 110.0; // TUNE/LIVE Forward soft limit  VERIFY
        public static final double PIVOT_ALLOWED_ERROR = 3.0; // TUNE/LIVE
        public static final double PIVOT_AT_TARGET_MAX_VELOCITY = 20.0; // TUNE/LIVE deg/s
        // REV MAXMotion profile-REGENERATION tolerance (NEO only; see ElevatorConstants). TUNE/LIVE.
        public static final double PIVOT_MAXMOTION_PROFILE_TOLERANCE = 30.0; // deg

        // NOT LIVE, and this is a GAP rather than a decision about safety. These
        // two are read by the Superstructure, which passes the number straight to
        // Intake.setRollerSpeed - so a live knob inside the Intake would be a
        // control that moved nothing, which is worse than no control at all.
        // Publishing them means the Superstructure calling a named method
        // (intake.runRollerIntake()) the way it already calls indexer.intake(),
        // and that is a two-line change. Every other
        // roller in the template (indexer, end effector) IS live, because those
        // are already driven by named methods.
        public static final double ROLLER_INTAKE_SPEED = 0.8;  // TUNE duty cycle
        public static final double ROLLER_EJECT_SPEED = -0.8;  // TUNE
        // Not live, and not used by anything either: no state currently asks the
        // roller to hold. Wire it into a state before tuning it.
        public static final double ROLLER_HOLD_SPEED = 0.05;   // TUNE light hold pressure

        // ---- Automatic jam clearing ----
        // A game piece wedged in the roller stalls the motor until a human
        // notices, which in a match is never. The Intake watches for a stall
        // while intaking and reverses the roller by itself for a moment to shake
        // the piece loose, then goes back to intaking. Nothing that calls the
        // intake has to know this is happening.
        //
        // A stall needs BOTH halves, because each is normal on its own: high
        // current alone is a roller working hard through a pile of pieces, and
        // low speed alone is a roller that is simply not being commanded.
        // Together they can only mean the motor is pushing hard against
        // something that will not move.
        //
        // The current threshold sits below the roller's current limit with
        // headroom, so a real stall (which pins AT the limit) trips it reliably.
        // AUTO is 0.75 x the limit the roller runs: the stator limit on a
        // TalonFX (45 A of the Kraken's 60 A), the smart limit on a SPARK (30 A
        // of a NEO's 40 A, 15 A of a NEO 550's 20 A), so it follows a motor
        // swap and a typed limit. A typed threshold at or above that limit
        // fails the boot check.
        //
        // All four jam-clearing numbers are LIVE, and they are the strongest case
        // in the whole template for live tuning: the only honest way to set them
        // is to jam the intake on purpose and watch Intake/Jammed, which is a
        // dozen redeploys otherwise.
        public static final double ROLLER_STALL_CURRENT_AMPS = AUTO; // TUNE/LIVE/AUTO amps (below the roller's limit)
        // Rotor rotations/sec. The roller has no gear ratio configured, so this
        // is motor shaft speed; free speed at ROLLER_INTAKE_SPEED is roughly
        // 75 rot/s, which is why 8 really does mean "basically not turning".
        public static final double ROLLER_STALL_VELOCITY_RPS = 8.0; // TUNE/LIVE
        // The stall must hold continuously for this long. Its job is to reject
        // roller SPIN-UP, which for a few tens of milliseconds looks exactly like
        // a stall: large current accelerating the roller's inertia, at near-zero
        // speed. Any single clean sample restarts the clock.
        public static final double ROLLER_STALL_DEBOUNCE_SEC = 0.15; // TUNE/LIVE
        // Full reverse, because the point is to break a wedge loose fast.
        public static final double ROLLER_UNJAM_SPEED = -1.0; // TUNE/LIVE
        // How long one reverse burst runs. With the debounce above, a jam costs
        // about half a second from wedge to moving again.
        public static final double UNJAM_DURATION_SEC = 0.35; // TUNE/LIVE

        // NOT LIVE: sim fidelity only.
        public static final double SIM_ARM_LENGTH_METERS = 0.35; // Estimate
        public static final double SIM_ARM_MASS_KG = 3.0;        // Estimate
    }

    // =========================================================================
    //  INDEXER  (example: single Kraken X60 roller)
    // =========================================================================
    /**
     * A conveyor/indexer roller that moves game pieces toward the shooter.
     * No sensor is wired in: {@link frc.robot.Sensors} shows how to add one that
     * tells when a piece is staged.
     */
    public static final class IndexerConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int MOTOR_ID = 22; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean INVERTED = false; // VERIFY/FIXED: positive output feeds toward the shooter
        // See ElevatorConstants for why both limits exist. LIVE, frozen while enabled.
        public static final double SUPPLY_CURRENT_LIMIT = 30; // TUNE/LIVE amps
        public static final double STATOR_CURRENT_LIMIT = 40; // TUNE/LIVE amps

        // All three LIVE. Feed speed in particular is a real match-day knob: too
        // slow and the shooter waits, too fast and two pieces arrive at once.
        public static final double FEED_SPEED = 0.6;   // TUNE/LIVE duty cycle toward the shooter
        public static final double INTAKE_SPEED = 0.4; // TUNE/LIVE pull a piece up from the intake
        public static final double EJECT_SPEED = -0.6; // TUNE/LIVE
    }

    // =========================================================================
    //  CLIMBER  (example: single Kraken X60 winch, position + soft limits)
    // =========================================================================
    /**
     * An endgame climber winch: one Kraken X60 in brake mode with PositionVoltage
     * and soft limits so it cannot over-travel. Measured in MECHANISM ROTATIONS;
     * zeroed at the fully-retracted position on init.
     */
    public static final class ClimberConstants {
        public static final Motor MOTOR = Hardware.MECHANISM_MOTOR; // FIXED: type a motor here if this one differs
        public static final int MOTOR_ID = 23; // Kraken X60  ADD/FIXED (wiring)

        public static final boolean INVERTED = false; // VERIFY/FIXED: positive output must EXTEND
        // A climber at full load IS a near-stalled motor, so the stator limit is
        // doing real work here. See ElevatorConstants. LIVE, frozen while enabled -
        // and on this mechanism the freeze matters most, because "enabled" is
        // exactly when the robot is hanging off it.
        public static final double SUPPLY_CURRENT_LIMIT = 60; // TUNE/LIVE amps (climbing pulls hard)
        public static final double STATOR_CURRENT_LIMIT = 80; // TUNE/LIVE amps

        public static final double GEAR_RATIO = 100.0; // VERIFY/FIXED (rotor rot per mechanism rot)

        public static final double kP = 5.0; // TUNE/LIVE
        public static final double kI = 0.0; // TUNE/LIVE
        public static final double kD = 0.0; // TUNE/LIVE

        // LIVE, frozen while enabled.
        public static final double MIN_POSITION = 0.0;  // TUNE/LIVE Reverse soft limit (mechanism rot)
        public static final double MAX_POSITION = 20.0; // TUNE/LIVE Forward soft limit (mechanism rot)  VERIFY

        // LIVE, frozen while enabled: how far the hooks go up and how far they pull down are the two
        // numbers a climb is actually made of, and they change with the field.
        public static final double RETRACTED = 0.0;  // TUNE/LIVE ADD real values (mechanism rot)
        public static final double EXTENDED = 18.0;  // TUNE/LIVE
        public static final double CLIMBED = 2.0;    // TUNE/LIVE
        public static final double ALLOWED_ERROR = 0.5; // TUNE/LIVE
        public static final double AT_TARGET_MAX_VELOCITY = 0.3; // TUNE/LIVE mechanism rot/s

        // NOT LIVE: the stick deadband is a controller property, not a robot one.
        public static final double MANUAL_DEADBAND = 0.1;
        public static final double MANUAL_SPEED_LIMIT = 0.5; // TUNE/LIVE
    }

    // =========================================================================
    //  LEDs  (example: CTRE CANdle, state-driven)
    // =========================================================================
    public static final class LEDConstants {
        public static final int CANDLE_ID = 24; // CANdle  ADD/FIXED (wiring)

        // FIXED: how many LEDs are physically soldered on to the strip. Every
        // animation is built once against the total at construction, so a live
        // value would not take effect anyway - and a wrong one addresses LEDs that
        // do not exist. The total is derived: a CANdle adds its own 8 onboard
        // LEDs in front of the strip (68 here), an addressable strip adds none.
        public static final int STRIP_LENGTH = 60; // VERIFY/FIXED (LEDs on the strip only)
        public static final double BRIGHTNESS = 0.6; // TUNE/LIVE 0-1 global scalar

        public static final double ENDGAME_WARNING_TIME = 20.0; // TUNE/LIVE Teleop seconds remaining to start the endgame pattern
    }

    // Sensors are documented as a reference CATALOG in Sensors.java and are not
    // wired into any subsystem by default (per the template's design), so there
    // is no SensorConstants section here. Put the CAN IDs / DIO / analog channels
    // for the sensors you add wherever you integrate them.

    // =========================================================================
    //  VISION  (Limelight OR PhotonVision, chosen with one constant)
    // =========================================================================
    /**
     * AprilTag pose estimation fused into odometry. Pick the backend with
     * {@link Hardware#VISION} - that ONE change swaps the entire vision
     * implementation (both are kept in {@link frc.robot.subsystems.vision.Vision}),
     * and NONE turns vision off. Fill in the config for whichever backend you use.
     */
    public static final class VisionConstants {
        // Reject vision while spinning faster than this (rad/s) - fast rotation
        // smears the estimate.
        public static final double MAX_ANGULAR_SPEED_FOR_VISION = 2.0; // TUNE/LIVE

        // The field's AprilTag layout. ADD: pick the EXPLICIT variant for the
        // event you are at - the "welded" vs "AndyMark" field perimeters place
        // tags ~an inch apart, silently shifting every vision pose if wrong.
        // kDefaultField is only acceptable until you know which field you play on.
        // The chosen enum name is logged as metadata at boot (see Robot).
        // FIXED: the tag layout is loaded once at class init, and it is a
        // statement about which field you are standing on, not a value to dial.
        public static final AprilTagFields FIELD_CHOICE = AprilTagFields.kDefaultField; // ADD/FIXED
        public static final AprilTagFieldLayout FIELD_LAYOUT = AprilTagFieldLayout.loadField(FIELD_CHOICE);
        // FIXED: the frame every pose this robot logs or publishes is in, as
        // Kinetic spells it. WPILib 2026 loads FIELD_LAYOUT with its origin at
        // the blue alliance wall, right side, and odometry, the vision bounds
        // checks, PathPlanner, and Limelight botpose_wpiblue all use that frame.
        // Dashboard publishes it once at startup. It must describe FIELD_LAYOUT's
        // origin; the two change together or not at all.
        public static final String FIELD_FRAME = "wpilib-blue-corner";
        public static final String FIELD_FRAME_TOPIC = "/Kinetic/FieldFrame";

        // Std-dev trust model (shared shape). Bigger = trusted less. [x, y, theta]
        // LIVE as four separate numbers (see Vision.java): the position half and
        // the heading half of each matrix. A matrix is not something a person can
        // drag, but "trust the camera more" and "trust its heading less" are.
        // NOTE: the live control publishes ONE position number per matrix and
        // applies it to both x and y, because nobody has ever wanted to trust a
        // camera sideways more than forwards. If you set x and y differently
        // here, the x entry is the one the live control starts from and the one
        // the robot uses for both.
        public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(4.0, 4.0, 8.0); // TUNE/LIVE
        public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, 1.0);  // TUNE/LIVE
        public static final double MAX_TAG_DISTANCE_METERS = 6.0; // TUNE/LIVE ignore estimates from farther tags
        public static final double MAX_POSE_AMBIGUITY = 0.2;      // TUNE/LIVE reject ambiguous single-tag solves

        // How recently a tag fix must have arrived for the pose to count as
        // "vision-known". Used to decide whether an auto should trust the current
        // (vision-seeded) pose or fall back to resetting to the path's start pose.
        public static final double RECENT_FIX_SECONDS = 2.0; // TUNE/LIVE

        // Observations older than this are rejected (STALE_TIMESTAMP) - the pose
        // estimator's history buffer only reaches ~1.5 s back, and a stale frame
        // says nothing about where the robot is NOW.
        public static final double MAX_OBSERVATION_AGE_SEC = 0.5; // TUNE/LIVE
        // The clocks of a camera and the robot differ a little. A frame farther in the
        // future than this has a wrong time, and would be fused at the wrong place.
        public static final double MAX_FUTURE_SEC = 0.1; // FIXED
        // A robot is on the floor. A solve that says otherwise is wrong.
        public static final double MAX_POSE_HEIGHT_METERS = 0.75; // FIXED

        // ---- Gross-outlier gate (POSE_JUMP) ----
        // No single camera frame should teleport the robot. Every other filter
        // asks whether a frame looks good on its own; this one asks whether it
        // agrees with where the robot already thinks it is, which is the only
        // check that catches a confident but wrong solve.
        //
        // Multi-tag gets double the allowance because it is much harder to get
        // badly wrong, so when it does disagree with odometry by a meter it is
        // usually odometry that drifted (wheel slip, a collision) and vision that
        // is right.
        public static final double MAX_POSE_JUMP_MULTI_METERS = 1.5;  // TUNE/LIVE
        public static final double MAX_POSE_JUMP_SINGLE_METERS = 0.75; // TUNE/LIVE
        // ...and the escape hatch, without which the gate is a trap that latches
        // shut. Put the robot on the field a few meters from where odometry was
        // seeded and every frame is "too far", so every frame is rejected and the
        // pose can never be corrected. After this long with nothing accepted, the
        // robot snaps to where the tags say it is, once SNAP_FRAMES frames in a
        // row have agreed with each other. One wrong frame can never do it.
        //
        // While disabled the snap sets the position and the heading. While enabled
        // it sets only the position, because the heading then belongs to the gyro.
        // It never happens during autonomous: a path follower would lunge at the
        // new error. If you see
        // the pose jump again and again during a match, the wheels slip a lot or a
        // camera mounting is wrong.
        public static final double POSE_JUMP_BYPASS_SEC = 2.0; // TUNE/LIVE
        public static final int SNAP_FRAMES = 10; // TUNE: frames in a row that must agree
        public static final double SNAP_AGREEMENT_METERS = 0.5; // TUNE: how close those frames must be to each other
        // AUTONOMOUS, by how far the tags and the pose are apart. Keep the numbers in
        // this order, or a robot placed 0.9 m off starts its auto and then stops:
        //   up to MAX_POSE_JUMP_SINGLE_METERS (0.75 m): each frame corrects the pose a little.
        //   up to MAX_AUTO_CORRECTION_METERS (2 m): after SNAP_FRAMES frames that agree,
        //     the pose moves to the tags slowly, and the robot follows it back to its path.
        //   farther: after SNAP_FRAMES frames that agree, and at least AUTO_STOP_SEC, the
        //     auto stops. The robot could drive meters in the time that teleop waits.
        //     It still rolls: about 1 to 1.3 m from 3 m/s, SIMULATED. Your brakes will differ.
        // Before the start the limit is AutoConstants.MAX_START_ERROR_METERS (1 m).
        public static final double MAX_AUTO_CORRECTION_METERS = 2.0; // TUNE: clearly more than MAX_START_ERROR_METERS
        public static final double AUTO_STOP_SEC = 0.3; // TUNE: counted from the first frame that disagreed
        // The robot drives at most about this much faster than its path meanwhile.
        public static final double AUTO_CORRECTION_MPS = 0.5; // TUNE
        // The slow correction ends here, and each frame corrects the rest as usual.
        public static final double AUTO_CORRECTION_DONE_METERS = 0.2; // TUNE
        // While disabled the tags also give a real heading. A frame that disagrees
        // with the robot's heading by more than this counts as a jump too.
        public static final double MAX_HEADING_JUMP_DEG = 20.0; // TUNE

        // ---- LIMELIGHT backend ----
        // NetworkTables name is "limelight-" + entry. ADD your camera names (as
        // configured in the Limelight web UI).
        public static final String[] LIMELIGHT_NAMES = {"front"}; // ADD/FIXED (camera identity, not a knob)
        public static final int APRILTAG_PIPELINE = 0; // FIXED: pushed to the camera at boot
        // Robot-to-camera mounting, pushed to each Limelight at boot so the
        // number in code (reviewable, versioned) is the number the camera uses -
        // not whatever was last typed into the web UI. Paired 1:1 with
        // LIMELIGHT_NAMES (must be the same length - checked at boot).
        // {forward m, side m, up m, roll deg, pitch deg, yaw deg}.
        // The signs of side and pitch are the camera's convention, and this template has not
        // checked them on a real camera. Limelight's pages disagree about side (one says that
        // right is positive, another left), and one gives a pitch of -30 as tilted down.
        // Check both in the camera's own 3D view: README, "Vision".
        // FIXED, and this is the same argument as the swerve encoder offsets: a
        // camera mounting is where the camera physically is. Every pose the
        // camera reports is measured through it, so a nudged mounting moves the
        // whole robot on the field map and looks exactly like a vision problem.
        public static final double[][] LIMELIGHT_ROBOT_TO_CAMERA = {
            {0.3, 0.0, 0.2, 0.0, -15.0, 0.0}, // VERIFY: front camera mounting
        };

        // ---- PHOTONVISION backend ----
        // Camera names as configured in the PhotonVision web UI, paired 1:1 with
        // the robot-to-camera transforms (+X fwd, +Y left, +Z up). ADD/VERIFY.
        // Pitch is negative for a camera that looks up: -15 degrees is tilted 15 degrees up.
        public static final String[] PHOTON_CAMERA_NAMES = {"front"}; // ADD/FIXED (camera identity, not a knob)
        // FIXED, same argument as LIMELIGHT_ROBOT_TO_CAMERA above: a camera
        // mounting is where the camera physically is, and every pose it reports
        // is measured through it.
        public static final Transform3d[] PHOTON_ROBOT_TO_CAMERAS = {
            new Transform3d(new Translation3d(0.3, 0.0, 0.2),
                new Rotation3d(0.0, Math.toRadians(-15), 0.0)) // VERIFY: front camera mounting
        };
    }

    // =========================================================================
    //  LOGGING  (indices for AdvantageScope 3D component poses)
    // =========================================================================
    /**
     * Indices into the {@code Draggables/Components} Pose3d[] published for
     * AdvantageScope's 3D articulated-component view (see Dashboard.java). The
     * order here MUST match the order in AdvantageScope's asset config.json.
     */
    public static final class LoggingConstants {
        public static final int ELEVATOR_CARRIAGE_INDEX = 0;
        public static final int ARM_INDEX = 1;
        public static final int WRIST_INDEX = 2;
        public static final int NUM_COMPONENTS = 3;

        // Robot-relative mounting reference points (meters). VERIFY against CAD.
        public static final double ARM_PIVOT_HEIGHT_METERS = 0.30; // Pivot height at 0 elevator height
        public static final double ARM_LENGTH_METERS = 0.40;       // For the 2D Mechanism2d drawing

        // ---- AdvantageKit deterministic replay ----
        // The robot runs in one of three modes:
        //   REAL   - on the roboRIO: log real hardware inputs to disk + NT.
        //   SIM    - on a laptop: physics sim fills the same inputs.
        //   REPLAY - re-run this code against a recorded .wpilog, with time
        //            driven by the log, to debug exactly what happened. Every
        //            subsystem reads only its logged IO inputs, so the logic is
        //            reproduced bit-for-bit.
        public enum Mode { REAL, SIM, REPLAY }

        // When NOT on real hardware, which mode to run. Set to REPLAY (and open a
        // log in AdvantageScope / use `./gradlew replayWatch`) to replay a match.
        public static final Mode SIM_MODE = Mode.SIM; // ADD: switch to REPLAY to replay logs

        // ---- Live tuning (TUNING-PROTOCOL.md) ----
        // When live tuning is ON, each closed-loop mechanism publishes its gains
        // under /Tuning/<Mechanism>/ and re-applies them on change (see
        // LoggedTunableNumber). It is locked out whenever an FMS is attached, and
        // every value is clamped to its declared range ON THE ROBOT.
        //
        // Three switches, in the order they are applied. You almost certainly
        // want to leave all three alone: the runtime switch below is how a tuning
        // session starts now, and it needs no redeploy.

        // 1. THE HARD OVERRIDE. False removes live tuning from this build
        //    entirely: no control topic is published, so there is nothing on the
        //    network for anything to write to, and no dashboard, no bug and no
        //    stranger on the field network can turn tuning on. Set it false for a
        //    competition build if you want that guarantee in the deployed code
        //    rather than in somebody remembering to flip a switch back.
        public static final boolean TUNING_AVAILABLE = true; // hard lockout when false

        // 2. THE STARTING POSITION of the runtime switch (frc.robot.util.TuningSwitch).
        //    Live tuning is now switched at RUNTIME by writing true to the boolean
        //    topic /Tuning/_Control/Enable (an Elastic Toggle Switch widget, or
        //    Glass, or AdvantageScope), so turning it on no longer costs a
        //    rebuild and a redeploy. This constant only decides where that switch
        //    starts on a freshly powered robot.
        //
        //    DEFAULTS OFF, and it is worth knowing why before you flip it.
        //    Dashboard values live only in robot RAM, so with tuning on the
        //    robot's behavior depends on whether anyone has typed anything since
        //    the last reboot - invisible state you cannot test or put in source
        //    control. And a dashboard that is unplugged or has crashed still
        //    leaves its last published numbers in place, so the robot keeps being
        //    steered by them. With it off, the robot runs exactly what is in the
        //    deployed code, every time. The FMS lockout covers the match; it does
        //    not cover the practice field, the pit, or the shop, which is where
        //    this bites.
        //
        //    Leave it false and flip the runtime switch for a tuning session;
        //    paste the numbers you like back into this file (the robot writes the
        //    list for you at /Tuning/_Snapshot) and switch it off again.
        public static final boolean TUNING_MODE = false; // TUNE workflow switch

        // 3. HOW LONG THE RUNTIME SWITCH IS REMEMBERED. It always survives a code
        //    restart, because redeploying is the most common thing that happens
        //    during a tuning session and re-enabling ten times an afternoon is how
        //    a team ends up leaving TUNING_MODE on for a season. By default it
        //    does NOT survive a power cycle: switching the robot off and on again
        //    is the boundary between the pit and the field and between one person
        //    and the next, and a robot that has just been powered up must be
        //    running exactly the code that was deployed to it. Set this true only
        //    for a long bench session on one mechanism, where the robot is
        //    power-cycled constantly and re-enabling every time is the friction
        //    that leads back to the bad habit. The full reasoning is on
        //    TuningSwitch.FLAG_FILE_NAME.
        public static final boolean TUNING_SURVIVES_POWER_CYCLE = false;

        /** REAL on the roboRIO; otherwise the configured {@link #SIM_MODE}. */
        public static Mode getMode() {
            return RobotBase.isReal() ? Mode.REAL : SIM_MODE;
        }
    }
}
