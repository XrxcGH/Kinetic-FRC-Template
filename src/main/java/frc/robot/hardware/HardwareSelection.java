package frc.robot.hardware;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.EndEffectorConstants;
import frc.robot.Constants.Hardware;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.LEDConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.Constants.WristConstants;

/**
 * Everything the derivation and the validation read, in one value: the
 * hardware selections and the typed inputs behind them. {@link Derived},
 * {@link Resolved}, and {@link HardwareValidation} take this record rather than
 * reading {@code Constants} directly, so a test can pass any combination.
 *
 * <p>Typed numbers follow the override rule: {@code Double.NaN} (named
 * {@code AUTO} in {@code Constants}) means "work it out", and any finite
 * number is the team's value, which always wins. A kV, a cruise speed, and an
 * acceleration never work out: NaN there is a missing value.
 *
 * <p>{@link #shipped()} builds the record from {@code Constants}: the
 * {@code Hardware} block, each mechanism's {@code MOTOR} line, and the typed
 * (or AUTO) numbers in each block.
 */
public record HardwareSelection(
        Motor driveMotor,
        Motor steerMotor,
        SwerveModule swerveModule,
        ModuleRatio moduleRatio,
        AbsEncoder absEncoder,
        Gyro gyro,
        Motor mechanismMotor,
        VisionBackend vision,
        LedBackend leds,
        PowerBackend power,
        GamePieceSensor gamePieceSensor,
        String canivoreName,
        boolean phoenixPro,
        SwerveInputs swerve,
        List<MechanismInputs> mechanisms,
        List<String> cameraNames,
        int ledStripLength,
        Set<VendorLibrary> vendorLibraries) {

    public HardwareSelection {
        mechanisms = List.copyOf(mechanisms);
        cameraNames = List.copyOf(cameraNames);
        vendorLibraries = vendorLibraries.isEmpty()
            ? EnumSet.noneOf(VendorLibrary.class) : EnumSet.copyOf(vendorLibraries);
    }

    /**
     * The swerve's typed inputs. NaN means AUTO for every field that has a
     * derivation; the frame measurements and the mass have none.
     */
    public record SwerveInputs(
            double driveGearRatio,
            double turnGearRatio,
            double wheelDiameterMeters,
            double trackWidthMeters,
            double wheelBaseMeters,
            double maxLinearSpeedMps,
            double driveKv,
            double odometryFrequencyHz,
            double driveCurrentLimit,
            double steerCurrentLimit,
            double robotMassKg,
            double bumperLengthMeters,
            double bumperWidthMeters,
            double robotMoi) {

        /** Every field AUTO (the drive kV, which never derives, included), with the given frame and mass. */
        public static SwerveInputs allAuto(double trackWidthMeters, double wheelBaseMeters,
                double robotMassKg, double bumperLengthMeters, double bumperWidthMeters) {
            double a = Double.NaN;
            return new SwerveInputs(a, a, a, trackWidthMeters, wheelBaseMeters, a, a, a, a, a,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, a);
        }

        public SwerveInputs withDriveGearRatio(double v) {
            return new SwerveInputs(v, turnGearRatio, wheelDiameterMeters, trackWidthMeters, wheelBaseMeters,
                maxLinearSpeedMps, driveKv, odometryFrequencyHz, driveCurrentLimit, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withTurnGearRatio(double v) {
            return new SwerveInputs(driveGearRatio, v, wheelDiameterMeters, trackWidthMeters, wheelBaseMeters,
                maxLinearSpeedMps, driveKv, odometryFrequencyHz, driveCurrentLimit, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withWheelDiameterMeters(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, v, trackWidthMeters, wheelBaseMeters,
                maxLinearSpeedMps, driveKv, odometryFrequencyHz, driveCurrentLimit, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withMaxLinearSpeedMps(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, v, driveKv, odometryFrequencyHz, driveCurrentLimit, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withDriveKv(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, maxLinearSpeedMps, v, odometryFrequencyHz, driveCurrentLimit, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withOdometryFrequencyHz(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, maxLinearSpeedMps, driveKv, v, driveCurrentLimit, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withDriveCurrentLimit(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, maxLinearSpeedMps, driveKv, odometryFrequencyHz, v, steerCurrentLimit,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withSteerCurrentLimit(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, maxLinearSpeedMps, driveKv, odometryFrequencyHz, driveCurrentLimit, v,
                robotMassKg, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withRobotMassKg(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, maxLinearSpeedMps, driveKv, odometryFrequencyHz, driveCurrentLimit,
                steerCurrentLimit, v, bumperLengthMeters, bumperWidthMeters, robotMoi);
        }

        public SwerveInputs withRobotMoi(double v) {
            return new SwerveInputs(driveGearRatio, turnGearRatio, wheelDiameterMeters, trackWidthMeters,
                wheelBaseMeters, maxLinearSpeedMps, driveKv, odometryFrequencyHz, driveCurrentLimit,
                steerCurrentLimit, robotMassKg, bumperLengthMeters, bumperWidthMeters, v);
        }
    }

    /** The typed values a mechanism has. Only the current limits may be AUTO; the rest stay typed (U6). */
    public enum Quantity { KV, CRUISE, ACCELERATION, SUPPLY_LIMIT, STATOR_LIMIT, STALL_CURRENT }

    /**
     * One typed field behind a {@link Quantity}.
     *
     * @param key   the live tunable key that publishes it, for example {@code "Arm/kV"}
     * @param field the {@code Constants} field a team edits, for example {@code "ArmConstants.kV"}
     * @param value the typed value, or NaN for AUTO
     */
    public record TypedField(String key, String field, double value) {}

    /**
     * One motor-driven mechanism (the intake is two: pivot and roller).
     *
     * @param name               a short name for log keys, for example {@code "Arm"}
     * @param motorField         the {@code Constants} field that selects its motor
     * @param motor              the selected motor
     * @param motorCount         motors on the one gearbox (2 for the elevator)
     * @param gearRatio          motor turns per mechanism turn (per drum turn for the elevator)
     * @param outputPerRotation  output units per mechanism turn: 360 for degrees,
     *                           inches per drum turn for the elevator, 1 for rotations
     * @param outputUnit         the output unit, for messages ("deg", "in", "rot")
     * @param typed              the fields this mechanism has, by quantity
     * @param gravityMassKg      mass for the kG suggestion, or NaN when gravity does not apply
     * @param gravityRadiusMeters lever arm for the kG suggestion (center of mass, or drum radius)
     */
    public record MechanismInputs(
            String name,
            String motorField,
            Motor motor,
            int motorCount,
            double gearRatio,
            String gearRatioField,
            double outputPerRotation,
            String outputUnit,
            Map<Quantity, TypedField> typed,
            double gravityMassKg,
            double gravityRadiusMeters) {

        public MechanismInputs {
            typed = typed.isEmpty() ? Map.of() : Collections.unmodifiableMap(new EnumMap<>(typed));
        }

        public MechanismInputs withMotor(Motor m) {
            return new MechanismInputs(name, motorField, m, motorCount, gearRatio, gearRatioField,
                outputPerRotation, outputUnit, typed, gravityMassKg, gravityRadiusMeters);
        }

        public MechanismInputs withGearRatio(double g) {
            return new MechanismInputs(name, motorField, motor, motorCount, g, gearRatioField,
                outputPerRotation, outputUnit, typed, gravityMassKg, gravityRadiusMeters);
        }

        /** The same mechanism with one typed field changed (NaN for AUTO). */
        public MechanismInputs withTyped(Quantity q, double value) {
            TypedField old = typed.get(q);
            if (old == null) {
                throw new IllegalArgumentException(name + " has no " + q + " field");
            }
            Map<Quantity, TypedField> next = new EnumMap<>(Quantity.class);
            next.putAll(typed);
            next.put(q, new TypedField(old.key(), old.field(), value));
            return new MechanismInputs(name, motorField, motor, motorCount, gearRatio, gearRatioField,
                outputPerRotation, outputUnit, next, gravityMassKg, gravityRadiusMeters);
        }
    }

    /** A mutable copy, for tests and for building variants. */
    public Builder toBuilder() { return new Builder(this); }

    /** The selection the shipped {@code Constants} describe. */
    public static HardwareSelection shipped() {
        SwerveInputs swerve = new SwerveInputs(
            SwerveConstants.DRIVE_GEAR_RATIO,
            SwerveConstants.TURN_GEAR_RATIO,
            SwerveConstants.WHEEL_DIAMETER_METERS,
            SwerveConstants.TRACK_WIDTH_METERS,
            SwerveConstants.WHEEL_BASE_METERS,
            SwerveConstants.MAX_LINEAR_SPEED_MPS,
            SwerveConstants.DRIVE_kV,
            SwerveConstants.ODOMETRY_FREQUENCY_HZ,
            SwerveConstants.DRIVE_CURRENT_LIMIT,
            SwerveConstants.TURN_STATOR_CURRENT_LIMIT,
            SwerveConstants.ROBOT_MASS_KG,
            SwerveConstants.BUMPER_LENGTH_METERS,
            SwerveConstants.BUMPER_WIDTH_METERS,
            SwerveConstants.ROBOT_MOI);

        List<MechanismInputs> mechs = new ArrayList<>();
        mechs.add(new MechanismInputs("Elevator", "ElevatorConstants.MOTOR",
            ElevatorConstants.MOTOR, 2,
            ElevatorConstants.GEAR_RATIO, "ElevatorConstants.GEAR_RATIO",
            ElevatorConstants.INCHES_PER_DRUM_ROTATION, "in",
            fields("Elevator", "ElevatorConstants",
                Quantity.KV, "kV", "kV", ElevatorConstants.kV,
                Quantity.CRUISE, "MaxVelocity", "MAX_VELOCITY", ElevatorConstants.MAX_VELOCITY,
                Quantity.ACCELERATION, "MaxAcceleration", "MAX_ACCELERATION", ElevatorConstants.MAX_ACCELERATION,
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", ElevatorConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", ElevatorConstants.STATOR_CURRENT_LIMIT),
            ElevatorConstants.SIM_CARRIAGE_MASS_KG,
            ElevatorConstants.INCHES_PER_DRUM_ROTATION * 0.0254 / (2.0 * Math.PI)));
        mechs.add(new MechanismInputs("Arm", "ArmConstants.MOTOR",
            ArmConstants.MOTOR, 1,
            ArmConstants.GEAR_RATIO, "ArmConstants.GEAR_RATIO", 360.0, "deg",
            fields("Arm", "ArmConstants",
                Quantity.KV, "kV", "kV", ArmConstants.kV,
                Quantity.CRUISE, "MaxVelocity", "MAX_VELOCITY", ArmConstants.MAX_VELOCITY,
                Quantity.ACCELERATION, "MaxAcceleration", "MAX_ACCELERATION", ArmConstants.MAX_ACCELERATION,
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", ArmConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", ArmConstants.STATOR_CURRENT_LIMIT),
            ArmConstants.SIM_ARM_MASS_KG, ArmConstants.SIM_ARM_LENGTH_METERS / 2.0));
        mechs.add(new MechanismInputs("Wrist", "WristConstants.MOTOR",
            WristConstants.MOTOR, 1,
            WristConstants.GEAR_RATIO, "WristConstants.GEAR_RATIO", 360.0, "deg",
            fields("Wrist", "WristConstants",
                Quantity.KV, "kV", "kV", WristConstants.kV,
                Quantity.CRUISE, "MaxVelocity", "MAX_VELOCITY", WristConstants.MAX_VELOCITY,
                Quantity.ACCELERATION, "MaxAcceleration", "MAX_ACCELERATION", WristConstants.MAX_ACCELERATION,
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", WristConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", WristConstants.STATOR_CURRENT_LIMIT),
            WristConstants.SIM_ARM_MASS_KG, WristConstants.SIM_ARM_LENGTH_METERS / 2.0));
        mechs.add(new MechanismInputs("EndEffector", "EndEffectorConstants.MOTOR",
            EndEffectorConstants.MOTOR, 1,
            1.0, null, 1.0, "rot",
            fields("EndEffector", "EndEffectorConstants",
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", EndEffectorConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", EndEffectorConstants.STATOR_CURRENT_LIMIT),
            Double.NaN, Double.NaN));
        mechs.add(new MechanismInputs("Turret", "TurretConstants.MOTOR",
            TurretConstants.MOTOR, 1,
            TurretConstants.GEAR_RATIO, "TurretConstants.GEAR_RATIO", 360.0, "deg",
            fields("Turret", "TurretConstants",
                Quantity.KV, "kV", "kV", TurretConstants.kV,
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", TurretConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", TurretConstants.STATOR_CURRENT_LIMIT),
            Double.NaN, Double.NaN));
        // One motor per flywheel: each wheel is its own gearbox.
        mechs.add(new MechanismInputs("Shooter", "ShooterConstants.MOTOR",
            ShooterConstants.MOTOR, 1,
            ShooterConstants.GEAR_RATIO, "ShooterConstants.GEAR_RATIO", 1.0, "rot",
            fields("Shooter", "ShooterConstants",
                Quantity.KV, "kV", "kV", ShooterConstants.kV,
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", ShooterConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", ShooterConstants.STATOR_CURRENT_LIMIT),
            Double.NaN, Double.NaN));
        mechs.add(new MechanismInputs("IntakePivot", "IntakeConstants.PIVOT_MOTOR",
            IntakeConstants.PIVOT_MOTOR, 1,
            IntakeConstants.PIVOT_GEAR_RATIO, "IntakeConstants.PIVOT_GEAR_RATIO", 360.0, "deg",
            fields("Intake", "IntakeConstants",
                Quantity.CRUISE, "PivotMaxVelocity", "PIVOT_MAX_VELOCITY", IntakeConstants.PIVOT_MAX_VELOCITY,
                Quantity.ACCELERATION, "PivotMaxAcceleration", "PIVOT_MAX_ACCELERATION", IntakeConstants.PIVOT_MAX_ACCELERATION,
                Quantity.SUPPLY_LIMIT, "PivotSupplyCurrentLimit", "PIVOT_SUPPLY_CURRENT_LIMIT", IntakeConstants.PIVOT_SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "PivotStatorCurrentLimit", "PIVOT_STATOR_CURRENT_LIMIT", IntakeConstants.PIVOT_STATOR_CURRENT_LIMIT),
            IntakeConstants.SIM_ARM_MASS_KG, IntakeConstants.SIM_ARM_LENGTH_METERS / 2.0));
        // The roller has no gear ratio configured: its speeds are motor-shaft speeds.
        mechs.add(new MechanismInputs("IntakeRoller", "IntakeConstants.ROLLER_MOTOR",
            IntakeConstants.ROLLER_MOTOR, 1,
            1.0, null, 1.0, "rot",
            fields("Intake", "IntakeConstants",
                Quantity.SUPPLY_LIMIT, "RollerSupplyCurrentLimit", "ROLLER_SUPPLY_CURRENT_LIMIT", IntakeConstants.ROLLER_SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "RollerStatorCurrentLimit", "ROLLER_STATOR_CURRENT_LIMIT", IntakeConstants.ROLLER_STATOR_CURRENT_LIMIT,
                Quantity.STALL_CURRENT, "StallCurrent", "ROLLER_STALL_CURRENT_AMPS", IntakeConstants.ROLLER_STALL_CURRENT_AMPS),
            Double.NaN, Double.NaN));
        mechs.add(new MechanismInputs("Indexer", "IndexerConstants.MOTOR",
            IndexerConstants.MOTOR, 1,
            1.0, null, 1.0, "rot",
            fields("Indexer", "IndexerConstants",
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", IndexerConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", IndexerConstants.STATOR_CURRENT_LIMIT),
            Double.NaN, Double.NaN));
        mechs.add(new MechanismInputs("Climber", "ClimberConstants.MOTOR",
            ClimberConstants.MOTOR, 1,
            ClimberConstants.GEAR_RATIO, "ClimberConstants.GEAR_RATIO", 1.0, "rot",
            fields("Climber", "ClimberConstants",
                Quantity.SUPPLY_LIMIT, "SupplyCurrentLimit", "SUPPLY_CURRENT_LIMIT", ClimberConstants.SUPPLY_CURRENT_LIMIT,
                Quantity.STATOR_LIMIT, "StatorCurrentLimit", "STATOR_CURRENT_LIMIT", ClimberConstants.STATOR_CURRENT_LIMIT),
            Double.NaN, Double.NaN));

        List<String> cameras;
        switch (Hardware.VISION) {
            case PHOTONVISION:
                cameras = List.of(VisionConstants.PHOTON_CAMERA_NAMES);
                break;
            case LIMELIGHT:
                cameras = List.of(VisionConstants.LIMELIGHT_NAMES);
                break;
            default:
                cameras = List.of();
                break;
        }

        return new HardwareSelection(
            Hardware.DRIVE_MOTOR,
            Hardware.STEER_MOTOR,
            Hardware.SWERVE_MODULE,
            Hardware.MODULE_RATIO,
            Hardware.ABS_ENCODER,
            Hardware.GYRO,
            Hardware.MECHANISM_MOTOR,
            Hardware.VISION,
            Hardware.LEDS,
            Hardware.POWER,
            Hardware.GAME_PIECE_SENSOR,
            Hardware.CANIVORE_NAME,
            Hardware.PHOENIX_PRO,
            swerve,
            mechs,
            cameras,
            LEDConstants.STRIP_LENGTH,
            presentLibraries());
    }

    /** The vendor libraries on the classpath. */
    public static Set<VendorLibrary> presentLibraries() {
        Set<VendorLibrary> out = EnumSet.noneOf(VendorLibrary.class);
        for (VendorLibrary lib : VendorLibrary.values()) {
            if (lib.isPresent()) {
                out.add(lib);
            }
        }
        return out;
    }

    /** (quantity, key suffix, field name, value) groups into a typed-field map. */
    private static Map<Quantity, TypedField> fields(String keyPrefix, String constantsClass, Object... groups) {
        Map<Quantity, TypedField> out = new EnumMap<>(Quantity.class);
        for (int i = 0; i < groups.length; i += 4) {
            Quantity q = (Quantity) groups[i];
            String key = keyPrefix + "/" + groups[i + 1];
            String field = constantsClass + "." + groups[i + 2];
            double value = ((Number) groups[i + 3]).doubleValue();
            out.put(q, new TypedField(key, field, value));
        }
        return out;
    }

    /** A mutable copy of a selection. */
    public static final class Builder {
        public Motor driveMotor;
        public Motor steerMotor;
        public SwerveModule swerveModule;
        public ModuleRatio moduleRatio;
        public AbsEncoder absEncoder;
        public Gyro gyro;
        public Motor mechanismMotor;
        public VisionBackend vision;
        public LedBackend leds;
        public PowerBackend power;
        public GamePieceSensor gamePieceSensor;
        public String canivoreName;
        public boolean phoenixPro;
        public SwerveInputs swerve;
        public List<MechanismInputs> mechanisms;
        public List<String> cameraNames;
        public int ledStripLength;
        public Set<VendorLibrary> vendorLibraries;

        private Builder(HardwareSelection s) {
            driveMotor = s.driveMotor;
            steerMotor = s.steerMotor;
            swerveModule = s.swerveModule;
            moduleRatio = s.moduleRatio;
            absEncoder = s.absEncoder;
            gyro = s.gyro;
            mechanismMotor = s.mechanismMotor;
            vision = s.vision;
            leds = s.leds;
            power = s.power;
            gamePieceSensor = s.gamePieceSensor;
            canivoreName = s.canivoreName;
            phoenixPro = s.phoenixPro;
            swerve = s.swerve;
            mechanisms = new ArrayList<>(s.mechanisms);
            cameraNames = new ArrayList<>(s.cameraNames);
            ledStripLength = s.ledStripLength;
            vendorLibraries = s.vendorLibraries.isEmpty()
                ? EnumSet.noneOf(VendorLibrary.class) : EnumSet.copyOf(s.vendorLibraries);
        }

        /** Sets every mechanism to one motor, the way MECHANISM_MOTOR will. */
        public Builder allMechanisms(Motor m) {
            mechanismMotor = m;
            mechanisms.replaceAll(x -> x.withMotor(m));
            return this;
        }

        /** Replaces the named mechanism. */
        public Builder mechanism(String name, java.util.function.UnaryOperator<MechanismInputs> edit) {
            boolean found = false;
            for (int i = 0; i < mechanisms.size(); i++) {
                if (mechanisms.get(i).name().equals(name)) {
                    mechanisms.set(i, edit.apply(mechanisms.get(i)));
                    found = true;
                }
            }
            if (!found) {
                throw new IllegalArgumentException("no mechanism named " + name);
            }
            return this;
        }

        public HardwareSelection build() {
            return new HardwareSelection(driveMotor, steerMotor, swerveModule, moduleRatio, absEncoder, gyro,
                mechanismMotor, vision, leds, power, gamePieceSensor, canivoreName, phoenixPro, swerve,
                mechanisms, cameraNames, ledStripLength, vendorLibraries);
        }
    }
}
