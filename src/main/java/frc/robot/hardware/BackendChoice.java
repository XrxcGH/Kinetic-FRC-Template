package frc.robot.hardware;

import java.util.ArrayList;
import java.util.List;

import frc.robot.Constants.LoggingConstants.Mode;
import frc.robot.hardware.HardwareSelection.MechanismInputs;
import frc.robot.hardware.HardwareValidation.Level;
import frc.robot.hardware.HardwareValidation.Problem;

/**
 * Which IO class {@link Backends} builds for each device, as data. This class
 * decides and {@code Backends} only constructs, so a test can check the choice
 * for every hardware combination without loading a vendor class.
 *
 * <p>Every choice follows the same three rules: REPLAY gets the no-op IO
 * (AdvantageKit replays the logged inputs, so no device code runs); SIM builds
 * what REAL builds for the mechanisms and vision, because those IOs carry their
 * own physics, and the swerve's own simulation for the modules and gyro; REAL
 * follows the selection.
 *
 * <p>{@link #notBuiltYet(HardwareSelection)} lists the selections whose IO does
 * not exist on this branch yet. The boot check treats them as errors, so a
 * robot never starts on a backend that would fail at construction.
 */
public final class BackendChoice {

    private BackendChoice() {}

    /** The swerve module IO. */
    public enum ModuleIoKind {
        /** {@code ModuleIOTalonFX}: TalonFX drive and steer, CANcoder fused or remote. */
        TALONFX,
        /** {@code ModuleIONeo}: SPARK drive and steer, CANcoder seeding the steer encoder. */
        SPARK,
        /** {@code ModuleIOSim}: physics only. */
        SIM,
        NO_OP
    }

    /** The gyro IO. */
    public enum GyroIoKind {
        /** {@code GyroIOPigeon2}. */
        PIGEON2,
        /** An ADIS16470 on the roboRIO's SPI port (not built yet). */
        ADIS16470,
        /** An ADIS16448 on the roboRIO's MXP and SPI ports (not built yet). */
        ADIS16448,
        /** A navX through Studica's library (not built yet). */
        NAVX,
        /**
         * No gyro IO: the swerve integrates its own heading from the module
         * states, in SIM and on a real robot with {@code GYRO = NONE}.
         */
        NO_OP
    }

    /** A mechanism's IO. */
    public enum MechanismIoKind {
        /** {@code XxxIOTalonFX}. */
        TALONFX,
        /** {@code XxxIONeo}. */
        SPARK,
        NO_OP
    }

    /** The vision IO. */
    public enum VisionIoKind {
        /** {@code VisionIOLimelight}. */
        LIMELIGHT,
        /** {@code VisionIOPhoton}. */
        PHOTONVISION,
        NO_OP
    }

    /** The module IO for a mode: by the drive motor's controller on REAL. */
    public static ModuleIoKind module(Mode mode, HardwareSelection s) {
        switch (mode) {
            case REAL:
                return controller(s.driveMotor(), "Hardware.DRIVE_MOTOR").isSpark()
                    ? ModuleIoKind.SPARK : ModuleIoKind.TALONFX;
            case SIM:
                return ModuleIoKind.SIM;
            default:
                return ModuleIoKind.NO_OP;
        }
    }

    /** The gyro IO for a mode: by {@code GYRO} on REAL, none otherwise. */
    public static GyroIoKind gyro(Mode mode, HardwareSelection s) {
        if (mode != Mode.REAL) {
            return GyroIoKind.NO_OP;
        }
        switch (s.gyro()) {
            case PIGEON2:
                return GyroIoKind.PIGEON2;
            case ADIS16470:
                return GyroIoKind.ADIS16470;
            case ADIS16448:
                return GyroIoKind.ADIS16448;
            case NAVX:
                return GyroIoKind.NAVX;
            default:
                return GyroIoKind.NO_OP;
        }
    }

    /** A mechanism's IO for a mode: by its motor's controller on REAL and SIM. */
    public static MechanismIoKind mechanism(Mode mode, Motor motor, String motorField) {
        if (mode == Mode.REPLAY) {
            return MechanismIoKind.NO_OP;
        }
        return controller(motor, motorField).isSpark() ? MechanismIoKind.SPARK : MechanismIoKind.TALONFX;
    }

    /** The vision IO for a mode: by {@code VISION} on REAL and SIM. */
    public static VisionIoKind vision(Mode mode, VisionBackend vision) {
        if (mode == Mode.REPLAY) {
            return VisionIoKind.NO_OP;
        }
        switch (vision) {
            case LIMELIGHT:
                return VisionIoKind.LIMELIGHT;
            case PHOTONVISION:
                return VisionIoKind.PHOTONVISION;
            default:
                return VisionIoKind.NO_OP;
        }
    }

    private static Controller controller(Motor motor, String field) {
        if (motor == null || motor.controller() == null) {
            throw new IllegalStateException(field + " = " + motor + " names no controller; HardwareValidation "
                + "refuses it.");
        }
        return motor.controller();
    }

    /**
     * Selections that validate but whose IO this branch does not have yet. Each
     * is an error, so the boot check stops the robot code with the fix instead
     * of a construction failure later.
     */
    public static List<Problem> notBuiltYet(HardwareSelection s) {
        List<Problem> out = new ArrayList<>();
        // To build: the SPARK Flex flag in ModuleIONeo and the XxxIONeo classes.
        if (isFlex(s.driveMotor())) {
            notYet(out, "Hardware.DRIVE_MOTOR", "DRIVE_MOTOR = " + s.driveMotor() + " runs on a SPARK Flex, "
                + "and the SPARK Flex swerve IO is not built yet. Use a SPARK MAX motor (NEO, NEO_2) for now.");
        }
        Motor steer = s.swerveModule() == null ? null : Derived.steerMotor(s);
        if (isFlex(steer)) {
            notYet(out, "Hardware.STEER_MOTOR", "The steer motor " + steer + " runs on a SPARK Flex, and the "
                + "SPARK Flex swerve IO is not built yet. Set STEER_MOTOR to a SPARK MAX motor for now.");
        }
        // To build: the data-port absolute-encoder mode in ModuleIONeo.
        AbsEncoder encoder = s.swerveModule() == null ? null : Derived.absEncoder(s);
        if (encoder == AbsEncoder.SPARK_DATA_PORT) {
            notYet(out, "Hardware.ABS_ENCODER", "ABS_ENCODER resolves to SPARK_DATA_PORT, and the SPARK "
                + "data-port encoder mode is not built yet. Fit a CANcoder and set ABS_ENCODER = CANCODER for now.");
        }
        // To build: GyroIOADIS16470, GyroIOADIS16448, and GyroIONavX.
        if (s.gyro() == Gyro.ADIS16470 || s.gyro() == Gyro.ADIS16448 || s.gyro() == Gyro.NAVX) {
            notYet(out, "Hardware.GYRO", "GYRO = " + s.gyro() + " is not built yet. Use PIGEON2 (or NONE, "
                + "which takes the heading from the wheels) for now.");
        }
        // The SPARK Flex again, for the mechanisms.
        for (MechanismInputs m : s.mechanisms()) {
            if (isFlex(m.motor())) {
                notYet(out, m.motorField(), m.motorField() + " = " + m.motor() + " runs on a SPARK Flex, and "
                    + "the SPARK Flex mechanism IO is not built yet. Use a SPARK MAX motor (NEO, NEO_2, NEO_550) "
                    + "for now.");
            }
        }
        // To build: the LED IO interface, and LedIOAddressable.
        if (s.leds() != LedBackend.CANDLE && s.leds() != LedBackend.NONE) {
            notYet(out, "Hardware.LEDS", "LEDS = " + s.leds() + " is not built yet; the LEDs drive a CANdle "
                + "until the LED IO lands. Use CANDLE or NONE for now.");
        }
        // To build: PowerIOPowerDistribution.
        if (s.power() != PowerBackend.NONE) {
            notYet(out, "Hardware.POWER", "POWER = " + s.power() + " is not built yet. Use NONE for now.");
        }
        // To build: the game-piece sensor IOs.
        if (s.gamePieceSensor() != GamePieceSensor.NONE) {
            notYet(out, "Hardware.GAME_PIECE_SENSOR", "GAME_PIECE_SENSOR = " + s.gamePieceSensor()
                + " is not built yet. Use NONE for now (the LEDs read \"no game piece\").");
        }
        return out;
    }

    private static boolean isFlex(Motor m) {
        return m != null && m.controller() == Controller.SPARK_FLEX;
    }

    private static void notYet(List<Problem> out, String field, String message) {
        out.add(new Problem(Level.ERROR, field, message));
    }
}
