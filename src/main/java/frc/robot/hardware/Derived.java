package frc.robot.hardware;

import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.Constants;

/**
 * The formulas that turn the catalogs and the typed measurements into the
 * values a team used to type: ratios, free speeds, current-limit defaults, and
 * the odometry rate, plus the kV seeds that are printed beside the typed kV.
 * Every method is a pure function of its arguments, so replay sees the same
 * numbers on every boot. {@link Resolved} applies the override rule on top of
 * these.
 *
 * <p>There is no fixed fraction, margin, or time constant here. Profile cruise
 * and acceleration are not derived (they stay typed until tuning suggests
 * them), and a kV seed is information only, never a value a motor uses.
 *
 * <p>Symbols in the javadoc: {@code f} is the motor free speed in rotations
 * per second (on the FOC curve when FOC applies), {@code G} is the reduction
 * in motor turns per output turn, and {@code d} is the wheel diameter.
 */
public final class Derived {

    private Derived() {}

    /** Battery voltage the kV seeds are computed at, volts. */
    public static final double NOMINAL_VOLTAGE = 12.0;

    /**
     * A roller's jam threshold as a fraction of the current limit the roller
     * actually runs (the stator limit on a TalonFX, the smart limit on a SPARK).
     * A jammed roller pins at that limit, so the threshold must sit below it;
     * 0.75 of the Kraken's 60 A stator default is the shipped 45 A.
     */
    public static final double STALL_FRACTION = 0.75;

    /** What PathPlanner may plan with in the paths of the template, m/s^2: "defaultMaxAccel" in its settings.json. A test
     *  compares the two. */
    public static final double PATH_ACCELERATION = 4.0;

    /** Phoenix signal rate on a CANivore (CAN FD), Hz. */
    public static final double ODOMETRY_HZ_CANIVORE = 250.0;

    /** Phoenix signal rate on the roboRIO's CAN bus (CAN 2.0), Hz. */
    public static final double ODOMETRY_HZ_RIO = 100.0;

    /** Standard gravity, m/s^2. */
    public static final double GRAVITY = 9.80665;

    /** How a swerve module reads its absolute angle, after AUTO is resolved. */
    public enum EncoderMode {
        /** CANcoder fused into the TalonFX's feedback (needs Phoenix Pro). */
        FUSED_CANCODER,
        /** CANcoder as a TalonFX remote sensor (no Pro license needed). */
        REMOTE_CANCODER,
        /** CANcoder read once at boot to seed a SPARK's relative encoder. */
        SEEDED_CANCODER,
        /** A SPARK data-port absolute encoder (MAXSwerve). */
        SPARK_DATA_PORT,
        /** No absolute encoder (simulation only), or not resolvable. */
        NONE
    }

    // ------------------------------------------------------------------
    // Shared
    // ------------------------------------------------------------------

    /**
     * True when the speed math uses the FOC curve: Phoenix Pro is licensed and
     * the motor is a TalonFX motor with an FOC curve. The TalonFX IOs request
     * FOC under the same condition, so the math and
     * the motors always agree.
     */
    public static boolean usesFoc(boolean phoenixPro, Motor motor) {
        return phoenixPro && motor != null && motor.controller() == Controller.TALONFX && motor.hasFoc();
    }

    // ------------------------------------------------------------------
    // Swerve
    // ------------------------------------------------------------------

    /** {@code STEER_MOTOR}, or the module's usual steer motor when it is AUTO. */
    public static Motor steerMotor(HardwareSelection s) {
        return s.steerMotor() == Motor.AUTO ? s.swerveModule().defaultSteer(s.driveMotor()) : s.steerMotor();
    }

    /** {@code ABS_ENCODER}, or the module's default when it is AUTO; null when CUSTOM leaves it AUTO. */
    public static AbsEncoder absEncoder(HardwareSelection s) {
        return s.absEncoder() == AbsEncoder.AUTO ? s.swerveModule().defaultEncoder() : s.absEncoder();
    }

    /**
     * Fused when Phoenix Pro is licensed and the steer motor is on a TalonFX;
     * remote on a TalonFX without Pro; seeded at boot on a SPARK.
     */
    public static EncoderMode encoderMode(AbsEncoder encoder, Motor steer, boolean phoenixPro) {
        if (encoder == null || encoder == AbsEncoder.NONE || encoder == AbsEncoder.AUTO
                || steer == null || steer == Motor.AUTO) {
            return EncoderMode.NONE;
        }
        if (encoder == AbsEncoder.SPARK_DATA_PORT) {
            return EncoderMode.SPARK_DATA_PORT;
        }
        if (steer.controller().isSpark()) {
            return EncoderMode.SEEDED_CANCODER;
        }
        return phoenixPro ? EncoderMode.FUSED_CANCODER : EncoderMode.REMOTE_CANCODER;
    }

    /** {@code MODULE_RATIO.reduction()}, or NaN when it is CUSTOM or the module does not offer it. */
    public static double driveRatio(SwerveModule module, ModuleRatio ratio) {
        return module.ratios().contains(ratio) ? ratio.reduction() : Double.NaN;
    }

    /** The module's steer ratio, or NaN when it is not CONFIRMED. */
    public static double steerRatio(SwerveModule module) {
        return module.steerRatio();
    }

    /** The module's nominal wheel diameter in meters, or NaN when it is not CONFIRMED. */
    public static double wheelDiameterMeters(SwerveModule module) {
        return module.nominalWheelDiameterMeters();
    }

    /** Theoretical free speed at the wheel, m/s: {@code f / G * pi * d}. */
    public static double maxLinearSpeedMps(Motor drive, boolean foc, double driveRatio, double wheelDiameterMeters) {
        return drive.freeSpeedRps(foc) / driveRatio * Math.PI * wheelDiameterMeters;
    }

    /**
     * The lowest typed top speed with which PathPlanner still plans full autos, m/s. It takes the difference to the free
     * speed for friction: the torque that the motor makes at the typed speed with 12 V is lost, and the rest of the torque
     * at the current limit must be enough for {@code pathAcceleration} ({@link #PATH_ACCELERATION} on the
     * robot). A robot that is too weak for that may lose a quarter of its torque, so a measured speed just below the free
     * speed does not warn.
     */
    public static double lowestSpeedForAutosMps(DCMotor atTheWheel, double currentLimit, double wheelRadiusMeters,
            double massKg, double pathAcceleration) {
        double torque = atTheWheel.getTorque(currentLimit);
        double needed = Math.min(massKg / 4.0 * pathAcceleration * wheelRadiusMeters, 0.75 * torque);
        return atTheWheel.getSpeed(torque - needed, NOMINAL_VOLTAGE) * wheelRadiusMeters;
    }

    /**
     * Drive kV seed in volts per wheel radian per second:
     * {@code 12 / (2 * pi * f / G)}. Printed beside the typed DRIVE_kV, never
     * used in its place.
     */
    public static double driveKv(Motor drive, boolean foc, double driveRatio) {
        return NOMINAL_VOLTAGE / (2.0 * Math.PI * drive.freeSpeedRps(foc) / driveRatio);
    }

    /** Max angular speed, rad/s: {@code v_max / hypot(track / 2, base / 2)}, as the template computes it. */
    public static double maxAngularSpeedRadPerSec(double maxLinearSpeedMps, double trackWidthMeters,
            double wheelBaseMeters) {
        return maxLinearSpeedMps / Math.hypot(trackWidthMeters / 2.0, wheelBaseMeters / 2.0);
    }

    /**
     * The Phoenix odometry signal rate: 250 Hz on a CANivore, 100 Hz on the
     * roboRIO's CAN bus. SPARK drive modules have no high-rate thread and run at
     * the main loop rate.
     */
    public static double odometryFrequencyHz(Motor drive, String canivoreName) {
        if (drive != null && drive.controller() != null && drive.controller().isSpark()) {
            return 1.0 / Constants.LOOP_PERIOD_SECS;
        }
        return (canivoreName != null && !canivoreName.isEmpty()) ? ODOMETRY_HZ_CANIVORE : ODOMETRY_HZ_RIO;
    }

    /**
     * Robot moment of inertia, kg m^2, estimated as a uniform box the size of
     * the bumpers: {@code mass * (L^2 + W^2) / 12}. An estimate, not a
     * derivation; validation warns while it is used.
     */
    public static double robotMoiEstimate(double massKg, double lengthMeters, double widthMeters) {
        return massKg * (lengthMeters * lengthMeters + widthMeters * widthMeters) / 12.0;
    }

    // ------------------------------------------------------------------
    // Mechanisms
    // ------------------------------------------------------------------

    /**
     * Free speed at the output, in output units per second:
     * {@code f / G * outputPerRotation} (360 for degrees, inches per drum turn
     * for the elevator, 1 for rotations).
     */
    public static double outputFreeSpeed(Motor motor, boolean foc, double gearRatio, double outputPerRotation) {
        return motor.freeSpeedRps(foc) / gearRatio * outputPerRotation;
    }

    /**
     * kV seed in volts per mechanism rotation per second (per drum rotation for
     * the elevator): {@code 12 / (f / G)}. With kS at zero this line passes
     * through the motor's own free-speed point and lies below the voltage it
     * needs at every lower speed, so it under-drives: a safe seed. It is printed
     * beside the typed kV as information and never replaces it: a loaded
     * mechanism's measured kV differs from this by far more than any threshold.
     */
    public static double mechanismKv(Motor motor, boolean foc, double gearRatio) {
        return NOMINAL_VOLTAGE / (motor.freeSpeedRps(foc) / gearRatio);
    }

    /** A roller's jam threshold, amps: {@code STALL_FRACTION * the applied current limit}. */
    public static double stallCurrent(double appliedCurrentLimit) {
        return STALL_FRACTION * appliedCurrentLimit;
    }

    /**
     * A kG suggestion in volts, logged next to the typed kG and never applied:
     * {@code m * g * r / (G * n * kT) * R}, with {@code kT = stallTorque /
     * stallCurrent} and {@code R = 12 / stallCurrent}. No gearbox efficiency,
     * so the real value is higher. Correct only when the mechanism's angle
     * convention is horizontal-zero.
     *
     * @param motorCount motors sharing the load
     * @param massKg     the moving mass
     * @param radiusMeters lever arm: center of mass for an arm, drum radius for an elevator
     */
    public static double kGSuggestion(Motor motor, boolean foc, double gearRatio, int motorCount,
            double massKg, double radiusMeters) {
        var dc = motor.dcMotor(1, foc);
        double kT = dc.stallTorqueNewtonMeters / dc.stallCurrentAmps;
        double resistance = dc.nominalVoltageVolts / dc.stallCurrentAmps;
        double torquePerMotor = massKg * GRAVITY * radiusMeters / (gearRatio * motorCount);
        return torquePerMotor / kT * resistance;
    }

    // ------------------------------------------------------------------
    // Electronics
    // ------------------------------------------------------------------

    /** LEDs to address: the controller's onboard LEDs, then the strip. */
    public static int ledCount(LedBackend backend, int stripLength) {
        return backend == LedBackend.NONE ? 0 : backend.onboardLeds() + stripLength;
    }
}
