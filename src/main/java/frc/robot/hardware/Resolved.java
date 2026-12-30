package frc.robot.hardware;

import java.lang.invoke.MethodHandles;
import java.math.BigDecimal;
import java.math.MathContext;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.hardware.HardwareSelection.MechanismInputs;
import frc.robot.hardware.HardwareSelection.Quantity;
import frc.robot.hardware.HardwareSelection.SwerveInputs;
import frc.robot.hardware.HardwareSelection.TypedField;

/**
 * The override rule, applied: every value that can be left AUTO resolves here,
 * and only here.
 *
 * <ol>
 *   <li>A typed value always wins, when it is a finite number.</li>
 *   <li>Otherwise the value is derived ({@link Derived}).</li>
 *   <li>Either way the source is recorded. A typed gear ratio more than 5%
 *       away from the catalog's is reported with both, because that is how a
 *       wrong ratio or a changed pinion shows up. No other value is held to a
 *       threshold.</li>
 * </ol>
 *
 * <p>Three kinds of value never derive ({@link Rule#TYPED_ONLY}): a kV, a
 * profile cruise speed, and a profile acceleration. They stay typed until
 * tuning suggests them. A kV carries a datasheet seed, which the log prints
 * beside the typed value as information only.
 *
 * <p>Code reads {@code Resolved.Arm.kV()}, not {@code ArmConstants.kV}, so an
 * AUTO (NaN) field can never leak into a gain. {@link #metadata()} is what the
 * robot records at boot, so a log says which values, and which sources,
 * produced it.
 */
public final class Resolved {

    /**
     * A typed ratio further than this fraction from the catalog's is reported
     * with both. Kinetic's existing cross-check threshold for measured against
     * theoretical ticks (the same 5% the FTC template uses), applied to ratios
     * only: a kV seed differs from a loaded mechanism's kV by far more, so a
     * threshold there would warn on every tuned robot.
     */
    public static final double DISAGREE_FRACTION = 0.05;

    /** How a value resolves, and what the log says beside it. */
    public enum Rule {
        /** Typed wins, else derived. No threshold. */
        DEFAULT,
        /** Typed wins, else derived; a typed value more than {@link #DISAGREE_FRACTION} off is reported with both. */
        RATIO,
        /**
         * Typed only: the derived number, when there is one, is a seed printed
         * beside the typed value and never used. An untyped value is
         * {@link Source#MISSING}.
         */
        TYPED_ONLY
    }

    /** Where a resolved value came from. */
    public enum Source {
        TYPED, DERIVED,
        /** Neither typed nor derivable. Validation reports it as an error naming the field. */
        MISSING
    }

    /**
     * One resolved value.
     *
     * @param key     the name it is logged under (the live tunable key where one exists)
     * @param field   the {@code Constants} field a team types to override it
     * @param value   the value code uses; NaN only when {@link Source#MISSING}
     * @param source  where {@code value} came from
     * @param typed   the typed value, or NaN for AUTO
     * @param derived the derived value, or NaN when it cannot be derived
     * @param basis   what the derivation used, for example "Kraken X60, 6065 rpm, G 60"
     * @param unit    the unit, for messages
     * @param rule    how it resolves, and what the log says beside it
     */
    public record Value(String key, String field, double value, Source source, double typed, double derived,
            String basis, String unit, Rule rule) {

        /**
         * True when a typed ratio is more than {@link #DISAGREE_FRACTION} away
         * from the derived one. Always false for any value that is not a ratio.
         */
        public boolean disagrees() {
            return rule == Rule.RATIO && source == Source.TYPED && Double.isFinite(derived) && derived != 0.0
                && Math.abs(typed - derived) > DISAGREE_FRACTION * Math.abs(derived);
        }

        /** True when a typed-only value carries a datasheet seed to print beside it. */
        public boolean hasSeed() {
            return rule == Rule.TYPED_ONLY && Double.isFinite(derived);
        }

        /**
         * One line for the log: "5.357 derived (SDS_MK4I L3_PLUS)", "6.9 typed",
         * "6.2 typed; derived 5.357 (...) differs by more than 5%", or, for a kV,
         * "0 typed; datasheet seed 7.123 (...), information only".
         */
        public String describe() {
            String u = unit.isEmpty() ? "" : " " + unit;
            switch (source) {
                case DERIVED:
                    return fmt(value) + u + " derived (" + basis + ")";
                case TYPED:
                    if (disagrees()) {
                        return fmt(value) + u + " typed; derived " + fmt(derived) + u + " (" + basis
                            + ") differs by more than " + Math.round(DISAGREE_FRACTION * 100) + "%";
                    }
                    if (hasSeed()) {
                        return fmt(value) + u + " typed; datasheet seed " + fmt(derived) + u + " (" + basis
                            + "), information only";
                    }
                    return fmt(value) + u + " typed";
                default:
                    return "missing: type " + field;
            }
        }
    }

    /**
     * The override rule for one value: the typed value if it is finite, else
     * the derived value, else {@link Source#MISSING}.
     */
    public static Value resolve(String key, String field, double typed, double derived, String basis, String unit) {
        return resolve(key, field, typed, derived, basis, unit, Rule.DEFAULT);
    }

    /** {@link #resolve} for a gear ratio: a typed ratio far from the catalog's is reported with both. */
    public static Value resolveRatio(String key, String field, double typed, double derived, String basis,
            String unit) {
        return resolve(key, field, typed, derived, basis, unit, Rule.RATIO);
    }

    /**
     * A value that never derives (a kV, a cruise speed, an acceleration): the
     * typed value, or {@link Source#MISSING}. {@code seed} is printed beside a
     * typed value and never used; NaN when there is none.
     */
    public static Value typedOnly(String key, String field, double typed, double seed, String basis, String unit) {
        return resolve(key, field, typed, seed, basis, unit, Rule.TYPED_ONLY);
    }

    private static Value resolve(String key, String field, double typed, double derived, String basis, String unit,
            Rule rule) {
        if (Double.isFinite(typed)) {
            return new Value(key, field, typed, Source.TYPED, typed, derived, basis, unit, rule);
        }
        if (Double.isFinite(derived) && rule != Rule.TYPED_ONLY) {
            return new Value(key, field, derived, Source.DERIVED, typed, derived, basis, unit, rule);
        }
        return new Value(key, field, Double.NaN, Source.MISSING, typed, derived, basis, unit, rule);
    }

    /** Four significant figures, no trailing zeros, no exponent: 7.123, 6065, 0.1012. */
    public static String fmt(double v) {
        if (!Double.isFinite(v)) {
            return Double.toString(v);
        }
        if (v == 0.0) {
            return "0";
        }
        return new BigDecimal(v).round(new MathContext(4)).stripTrailingZeros().toPlainString();
    }

    // ------------------------------------------------------------------
    // Resolved swerve and mechanism values
    // ------------------------------------------------------------------

    /** The resolved swerve. */
    public record SwerveValues(
            Motor driveMotor,
            Motor steerMotor,
            AbsEncoder absEncoder,
            Derived.EncoderMode encoderMode,
            boolean driveFoc,
            boolean steerFoc,
            Value driveGearRatio,
            Value turnGearRatio,
            Value wheelDiameterMeters,
            Value maxLinearSpeedMps,
            Value driveKv,
            Value odometryFrequencyHz,
            Value driveCurrentLimit,
            Value steerCurrentLimit,
            Value robotMoi,
            double theoreticalMaxSpeedMps,
            double maxAngularSpeedRadPerSec) {

        public double wheelRadiusMeters() { return wheelDiameterMeters.value() / 2.0; }

        /** The drive motors' WPILib model, on the FOC curve when FOC applies. */
        public DCMotor driveDcMotor(int count) { return driveMotor.dcMotor(count, driveFoc); }

        /** The steer motors' WPILib model, on the FOC curve when FOC applies. */
        public DCMotor steerDcMotor(int count) { return steerMotor.dcMotor(count, steerFoc); }

        public List<Value> values() {
            return List.of(driveGearRatio, turnGearRatio, wheelDiameterMeters, maxLinearSpeedMps, driveKv,
                odometryFrequencyHz, driveCurrentLimit, steerCurrentLimit, robotMoi);
        }
    }

    /** One resolved mechanism. Only the quantities the mechanism has a field for are present. */
    public record MechanismValues(
            MechanismInputs inputs,
            boolean foc,
            double freeSpeed,
            double kGSuggestion,
            Map<Quantity, Value> values) {

        public String name() { return inputs.name(); }

        public Motor motor() { return inputs.motor(); }

        /** The mechanism's motors as one WPILib model, for its sim plant. */
        public DCMotor dcMotor() { return inputs.motor().dcMotor(inputs.motorCount(), foc); }

        public boolean has(Quantity q) { return values.containsKey(q); }

        public Value value(Quantity q) {
            Value v = values.get(q);
            if (v == null) {
                throw new IllegalArgumentException(inputs.name() + " has no " + q + " field");
            }
            return v;
        }

        public Value kV() { return value(Quantity.KV); }

        public Value cruise() { return value(Quantity.CRUISE); }

        public Value acceleration() { return value(Quantity.ACCELERATION); }

        public Value supplyCurrentLimit() { return value(Quantity.SUPPLY_LIMIT); }

        public Value statorCurrentLimit() { return value(Quantity.STATOR_LIMIT); }

        public Value stallCurrent() { return value(Quantity.STALL_CURRENT); }

        /** The current limit the motor runs (stator on a TalonFX, smart on a SPARK), or null. */
        public Value appliedCurrentLimit() { return Resolved.appliedCurrentLimit(motor(), values); }
    }

    private final HardwareSelection selection;
    private final SwerveValues swerve;
    private final Map<String, MechanismValues> mechanisms;

    private Resolved(HardwareSelection selection, SwerveValues swerve, Map<String, MechanismValues> mechanisms) {
        this.selection = selection;
        this.swerve = swerve;
        this.mechanisms = Collections.unmodifiableMap(mechanisms);
    }

    /** Resolves every value of a selection. Never throws; {@link HardwareValidation} reports problems. */
    public static Resolved of(HardwareSelection s) {
        Map<String, MechanismValues> mechs = new LinkedHashMap<>();
        for (MechanismInputs m : s.mechanisms()) {
            mechs.put(m.name(), resolveMechanism(m, s.phoenixPro()));
        }
        return new Resolved(s, resolveSwerve(s), mechs);
    }

    private static final class Holder {
        static final Resolved SHIPPED = of(HardwareSelection.shipped());
    }

    /** The shipped robot, resolved once at class load. */
    public static Resolved shipped() { return Holder.SHIPPED; }

    public HardwareSelection selection() { return selection; }

    public SwerveValues swerve() { return swerve; }

    public Collection<MechanismValues> mechanisms() { return mechanisms.values(); }

    public MechanismValues mechanism(String name) {
        MechanismValues m = mechanisms.get(name);
        if (m == null) {
            throw new IllegalArgumentException("HardwareSelection.shipped() has no mechanism named " + name);
        }
        return m;
    }

    /** Every resolved value, swerve first, then each mechanism in order. */
    public List<Value> values() {
        List<Value> out = new ArrayList<>(swerve.values());
        for (MechanismValues m : mechanisms.values()) {
            out.addAll(m.values().values());
        }
        return out;
    }

    /** The mechanism that has a value logged under {@code key}, or null. */
    public MechanismValues mechanismFor(String key) {
        for (MechanismValues m : mechanisms.values()) {
            for (Value v : m.values().values()) {
                if (v.key().equals(key)) {
                    return m;
                }
            }
        }
        return null;
    }

    /** The resolved value logged under {@code key}, or null. */
    public Value value(String key) {
        for (Value v : values()) {
            if (v.key().equals(key)) {
                return v;
            }
        }
        return null;
    }

    /**
     * What the robot records as log metadata at boot, keyed under
     * {@code Hardware/}: the selections (with what AUTO resolved to) and every
     * resolved value with its source.
     */
    public Map<String, String> metadata() {
        HardwareSelection s = selection;
        Map<String, String> out = new LinkedHashMap<>();
        out.put("Hardware/DriveMotor", s.driveMotor().name());
        out.put("Hardware/SteerMotor", s.steerMotor() == Motor.AUTO
            ? swerve.steerMotor().name() + " (AUTO: " + s.swerveModule().name() + " default)"
            : swerve.steerMotor().name());
        out.put("Hardware/SwerveModule", s.swerveModule().name());
        out.put("Hardware/ModuleRatio", s.moduleRatio().name());
        out.put("Hardware/AbsEncoder", (swerve.absEncoder() == null ? "none" : swerve.absEncoder().name())
            + (s.absEncoder() == AbsEncoder.AUTO ? " (AUTO)" : "") + ", " + swerve.encoderMode().name());
        out.put("Hardware/Gyro", s.gyro().name());
        out.put("Hardware/MechanismMotor", s.mechanismMotor().name());
        out.put("Hardware/Vision", s.vision().name());
        out.put("Hardware/LEDs", s.leds().name() + ", " + Derived.ledCount(s.leds(), s.ledStripLength()) + " LEDs");
        out.put("Hardware/Power", s.power().name());
        out.put("Hardware/GamePieceSensor", s.gamePieceSensor().name());
        out.put("Hardware/CANivore", s.canivoreName().isEmpty() ? "none" : s.canivoreName());
        out.put("Hardware/PhoenixPro", Boolean.toString(s.phoenixPro()));
        out.put("Hardware/Swerve/TheoreticalMaxSpeed", fmt(swerve.theoreticalMaxSpeedMps()) + " m/s");
        for (Value v : swerve.values()) {
            out.put("Hardware/" + v.key(), v.describe());
        }
        for (MechanismValues m : mechanisms.values()) {
            out.put("Hardware/" + m.name() + "/Motor", m.motor().name());
            out.put("Hardware/" + m.name() + "/FreeSpeed", fmt(m.freeSpeed()) + " " + m.inputs().outputUnit() + "/s");
            if (Double.isFinite(m.kGSuggestion())) {
                out.put("Hardware/" + m.name() + "/kGSuggestion",
                    fmt(m.kGSuggestion()) + " V (logged only; the typed kG is used)");
            }
            for (Value v : m.values().values()) {
                out.put("Hardware/" + v.key(), v.describe());
            }
        }
        return out;
    }

    /** {@link #metadata()} as console lines, one per value. */
    public List<String> report() {
        List<String> out = new ArrayList<>();
        metadata().forEach((k, v) -> out.add(k + " = " + v));
        return out;
    }

    // ------------------------------------------------------------------
    // Resolution
    // ------------------------------------------------------------------

    private static boolean resolvable(Motor m) {
        return m != null && m != Motor.AUTO;
    }

    private static SwerveValues resolveSwerve(HardwareSelection s) {
        SwerveInputs in = s.swerve();
        SwerveModule module = s.swerveModule();
        Motor drive = s.driveMotor();
        Motor steer = Derived.steerMotor(s);
        AbsEncoder encoder = Derived.absEncoder(s);
        boolean driveFoc = Derived.usesFoc(s.phoenixPro(), drive);
        boolean steerFoc = Derived.usesFoc(s.phoenixPro(), steer);
        boolean driveOk = resolvable(drive);

        Value g = resolveRatio("Swerve/DriveGearRatio", "SwerveConstants.DRIVE_GEAR_RATIO", in.driveGearRatio(),
            Derived.driveRatio(module, s.moduleRatio()), module.name() + " " + s.moduleRatio().name(), "");
        Value gs = resolveRatio("Swerve/TurnGearRatio", "SwerveConstants.TURN_GEAR_RATIO", in.turnGearRatio(),
            Derived.steerRatio(module), module.name() + " steer", "");
        Value d = resolve("Swerve/WheelDiameter", "SwerveConstants.WHEEL_DIAMETER_METERS",
            in.wheelDiameterMeters(), Derived.wheelDiameterMeters(module), module.name() + " nominal wheel", "m");

        double vMax = driveOk && g.value() > 0 && d.value() > 0
            ? Derived.maxLinearSpeedMps(drive, driveFoc, g.value(), d.value()) : Double.NaN;
        String speedBasis = driveOk
            ? drive.displayName() + ", " + fmt(drive.freeSpeedRpm(driveFoc)) + " rpm" + (driveFoc ? " FOC" : "")
                + ", G " + fmt(g.value()) + ", wheel " + fmt(d.value()) + " m"
            : "DRIVE_MOTOR not resolved";
        Value speed = resolve("Swerve/MaxLinearSpeed", "SwerveConstants.MAX_LINEAR_SPEED_MPS",
            in.maxLinearSpeedMps(), vMax, speedBasis, "m/s");

        double kv = driveOk && g.value() > 0 ? Derived.driveKv(drive, driveFoc, g.value()) : Double.NaN;
        Value driveKv = typedOnly("Swerve/DriveKv", "SwerveConstants.DRIVE_kV", in.driveKv(), kv,
            driveOk ? drive.displayName() + ", G " + fmt(g.value()) : "DRIVE_MOTOR not resolved",
            "V per wheel rad/s");

        Value odo = resolve("Swerve/OdometryFrequency", "SwerveConstants.ODOMETRY_FREQUENCY_HZ",
            in.odometryFrequencyHz(), driveOk ? Derived.odometryFrequencyHz(drive, s.canivoreName()) : Double.NaN,
            driveOk && drive.controller().isSpark() ? "SPARK modules run at the main loop"
                : (s.canivoreName().isEmpty() ? "roboRIO CAN bus" : "CANivore " + s.canivoreName()),
            "Hz");

        double driveDefault = driveOk && drive.isDriveMotor() ? drive.currentLimits().swerveDrive() : Double.NaN;
        Value driveCurrent = resolve("Swerve/DriveCurrentLimit", "SwerveConstants.DRIVE_CURRENT_LIMIT",
            in.driveCurrentLimit(), driveDefault, familyBasis(drive), "A");
        double steerDefault = resolvable(steer) ? steer.currentLimits().swerveSteer() : Double.NaN;
        Value steerCurrent = resolve("Swerve/SteerCurrentLimit", "SwerveConstants.TURN_STATOR_CURRENT_LIMIT",
            in.steerCurrentLimit(), steerDefault, familyBasis(steer), "A");

        Value moi = resolve("Swerve/RobotMOI", "SwerveConstants.ROBOT_MOI", in.robotMoi(),
            Derived.robotMoiEstimate(in.robotMassKg(), in.bumperLengthMeters(), in.bumperWidthMeters()),
            "box estimate from " + fmt(in.robotMassKg()) + " kg and " + fmt(in.bumperLengthMeters()) + " x "
                + fmt(in.bumperWidthMeters()) + " m bumpers",
            "kg m^2");

        double omega = Derived.maxAngularSpeedRadPerSec(speed.value(), in.trackWidthMeters(), in.wheelBaseMeters());
        return new SwerveValues(drive, steer, encoder,
            Derived.encoderMode(encoder, steer, s.phoenixPro()), driveFoc, steerFoc,
            g, gs, d, speed, driveKv, odo, driveCurrent, steerCurrent, moi, vMax, omega);
    }

    /**
     * The current limit a mechanism's motor actually runs: the stator limit on
     * a TalonFX, the smart limit (the supply field) on a SPARK. Null when the
     * motor or the limit is not resolved.
     */
    static Value appliedCurrentLimit(Motor motor, Map<Quantity, Value> values) {
        if (!resolvable(motor)) {
            return null;
        }
        Value v = values.get(motor.controller().isSpark() ? Quantity.SUPPLY_LIMIT : Quantity.STATOR_LIMIT);
        return v == null || !Double.isFinite(v.value()) ? null : v;
    }

    private static String familyBasis(Motor m) {
        if (!resolvable(m)) {
            return "motor not resolved";
        }
        return m.displayName() + " default" + (m.currentLimits().templateDefault() ? " (template default)" : "");
    }

    private static MechanismValues resolveMechanism(MechanismInputs m, boolean phoenixPro) {
        Motor motor = m.motor();
        boolean ok = resolvable(motor) && m.gearRatio() > 0 && Double.isFinite(m.gearRatio());
        boolean foc = Derived.usesFoc(phoenixPro, motor);
        double free = ok ? Derived.outputFreeSpeed(motor, foc, m.gearRatio(), m.outputPerRotation()) : Double.NaN;
        String unit = m.outputUnit();
        String motorBasis = ok
            ? motor.displayName() + ", " + fmt(motor.freeSpeedRpm(foc)) + " rpm" + (foc ? " FOC" : "")
                + ", G " + fmt(m.gearRatio())
            : "motor or gear ratio not resolved";

        Map<Quantity, Value> values = new EnumMap<>(Quantity.class);
        for (Map.Entry<Quantity, TypedField> e : m.typed().entrySet()) {
            TypedField f = e.getValue();
            switch (e.getKey()) {
                case KV:
                    values.put(Quantity.KV, typedOnly(f.key(), f.field(), f.value(),
                        ok ? Derived.mechanismKv(motor, foc, m.gearRatio()) : Double.NaN, motorBasis,
                        "V per " + (unit.equals("in") ? "drum" : "mechanism") + " rot/s"));
                    break;
                case CRUISE:
                    // Typed until tuning suggests one. The free speed is logged beside
                    // it, and validation warns when the typed cruise is above it.
                    values.put(Quantity.CRUISE, typedOnly(f.key(), f.field(), f.value(), Double.NaN,
                        "free speed " + fmt(free) + " " + unit + "/s", unit + "/s"));
                    break;
                case ACCELERATION:
                    values.put(Quantity.ACCELERATION, typedOnly(f.key(), f.field(), f.value(), Double.NaN,
                        "typed until tuning suggests one", unit + "/s^2"));
                    break;
                default:
                    break;
            }
        }
        TypedField supply = m.typed().get(Quantity.SUPPLY_LIMIT);
        if (supply != null) {
            values.put(Quantity.SUPPLY_LIMIT, resolve(supply.key(), supply.field(), supply.value(),
                resolvable(motor) ? motor.currentLimits().mechanismSupply() : Double.NaN,
                familyBasis(motor) + (resolvable(motor) && motor.controller().isSpark() ? ", SPARK smart limit" : ""),
                "A"));
        }
        TypedField stator = m.typed().get(Quantity.STATOR_LIMIT);
        if (stator != null) {
            values.put(Quantity.STATOR_LIMIT, resolve(stator.key(), stator.field(), stator.value(),
                resolvable(motor) ? motor.currentLimits().mechanismStator() : Double.NaN,
                familyBasis(motor) + (resolvable(motor) && motor.controller().isSpark()
                    ? ", not applied on a SPARK" : ""),
                "A"));
        }
        // A jam threshold follows the limit the motor runs, which a jam pins at.
        TypedField stall = m.typed().get(Quantity.STALL_CURRENT);
        if (stall != null) {
            Value applied = appliedCurrentLimit(motor, values);
            values.put(Quantity.STALL_CURRENT, resolve(stall.key(), stall.field(), stall.value(),
                applied == null ? Double.NaN : Derived.stallCurrent(applied.value()),
                applied == null ? "applied current limit not resolved"
                    : fmt(Derived.STALL_FRACTION) + " x " + applied.key() + " " + fmt(applied.value()) + " A",
                "A"));
        }

        double kG = ok && Double.isFinite(m.gravityMassKg()) && Double.isFinite(m.gravityRadiusMeters())
            ? Derived.kGSuggestion(motor, foc, m.gearRatio(), m.motorCount(), m.gravityMassKg(),
                m.gravityRadiusMeters())
            : Double.NaN;
        return new MechanismValues(m, foc, free, kG, Collections.unmodifiableMap(values));
    }

    // ------------------------------------------------------------------
    // The shipped robot, by name. These are what subsystems and IOs read.
    // ------------------------------------------------------------------

    /** The shipped swerve. */
    public static final class Swerve {
        private Swerve() {}

        private static SwerveValues v() { return shipped().swerve(); }

        public static Motor driveMotor() { return v().driveMotor(); }

        public static Motor steerMotor() { return v().steerMotor(); }

        public static AbsEncoder absEncoder() { return v().absEncoder(); }

        public static Derived.EncoderMode encoderMode() { return v().encoderMode(); }

        public static DCMotor driveDcMotor(int count) { return v().driveDcMotor(count); }

        public static DCMotor steerDcMotor(int count) { return v().steerDcMotor(count); }

        public static double driveGearRatio() { return v().driveGearRatio().value(); }

        public static double turnGearRatio() { return v().turnGearRatio().value(); }

        public static double wheelRadiusMeters() { return v().wheelRadiusMeters(); }

        public static double maxLinearSpeedMps() { return v().maxLinearSpeedMps().value(); }

        public static double maxAngularSpeedRadPerSec() { return v().maxAngularSpeedRadPerSec(); }

        public static double driveKv() { return v().driveKv().value(); }

        /** The physics drive kV (V per wheel rad/s), even when DRIVE_kV is typed. The simulator's plant matches it. */
        public static double derivedDriveKv() { return v().driveKv().derived(); }

        /** The motor's free speed through the ratio and the wheel (m/s), whatever MAX_LINEAR_SPEED_MPS says. */
        public static double theoreticalMaxSpeedMps() { return v().theoreticalMaxSpeedMps(); }

        /** True when the drive TalonFXs request FOC: PHOENIX_PRO and a motor that can run it. */
        public static boolean driveFoc() { return v().driveFoc(); }

        /** True when the steer TalonFXs request FOC. */
        public static boolean steerFoc() { return v().steerFoc(); }

        public static double odometryFrequencyHz() { return v().odometryFrequencyHz().value(); }

        public static double driveCurrentLimit() { return v().driveCurrentLimit().value(); }

        /** The top of the live drive current-limit range for the fitted drive motor. */
        public static double driveCurrentCeiling() { return driveMotor().currentLimits().swerveDriveCeiling(); }

        public static double steerCurrentLimit() { return v().steerCurrentLimit().value(); }

        /** The top of the live steer current-limit range for the fitted steer motor. */
        public static double steerCurrentCeiling() { return steerMotor().currentLimits().swerveSteerCeiling(); }

        public static double robotMoi() { return v().robotMoi().value(); }
    }

    /** The shipped LEDs. */
    public static final class Leds {
        private Leds() {}

        /** Every LED the controller addresses: a CANdle's onboard LEDs, then the strip. */
        public static int count() {
            HardwareSelection s = shipped().selection();
            return Derived.ledCount(s.leds(), s.ledStripLength());
        }
    }

    /** What the dashboard says about the shipped robot's current limit {@code key}. */
    public static String currentLimitText(String key, String onTalonFx) {
        return shipped().limitText(key, onTalonFx);
    }

    /**
     * A TalonFX has two limits, and {@code onTalonFx} describes the one under {@code key}. A
     * SPARK has one, set by the supply field, so there the text says what each field does.
     */
    String limitText(String key, String onTalonFx) {
        MechanismValues m = mechanismFor(key);
        if (!resolvable(m.motor()) || !m.motor().controller().isSpark()) {
            return onTalonFx;
        }
        String supplyKey = m.supplyCurrentLimit().key();
        String jam = m.has(Quantity.STALL_CURRENT)
            ? "A jammed motor pins at it, so keep " + m.stallCurrent().key() + " lower. " : "";
        return key.equals(supplyKey)
            ? "The one current limit of a SPARK (its smart current limit). It limits the motor's own current, so "
                + "it protects the motor and gearbox. Lower it if the motor gets hot. " + jam + "Takes effect the "
                + "next time the robot is disabled."
            : "Does NOTHING on this robot. Its motor runs on a SPARK, which has only one current limit: "
                + supplyKey + ". Change that one.";
    }

    /**
     * The mechanism that has the name of this class. Each class below asks for itself, so a copy
     * with a new class name can never run on the current limits and speeds of the original.
     */
    private static MechanismValues named(Class<?> mechanism) { return shipped().mechanism(mechanism.getSimpleName()); }

    /** The shipped elevator. Speeds in inches; kV per drum rotation. */
    public static final class Elevator {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Elevator() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double kV() { return MINE.kV().value(); }

        public static double maxVelocity() { return MINE.cruise().value(); }

        public static double maxAcceleration() { return MINE.acceleration().value(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }

        public static double kGSuggestion() { return MINE.kGSuggestion(); }
    }

    /** The shipped arm. Speeds in degrees; kV per arm rotation. */
    public static final class Arm {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Arm() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double kV() { return MINE.kV().value(); }

        public static double maxVelocity() { return MINE.cruise().value(); }

        public static double maxAcceleration() { return MINE.acceleration().value(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }

        public static double kGSuggestion() { return MINE.kGSuggestion(); }
    }

    /** The shipped wrist. Speeds in degrees; kV per wrist rotation. */
    public static final class Wrist {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Wrist() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double kV() { return MINE.kV().value(); }

        public static double maxVelocity() { return MINE.cruise().value(); }

        public static double maxAcceleration() { return MINE.acceleration().value(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }

        public static double kGSuggestion() { return MINE.kGSuggestion(); }
    }

    /** The shipped end effector roller. */
    public static final class EndEffector {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private EndEffector() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }
    }

    /** The shipped turret. Speeds in degrees; kV per turret rotation. */
    public static final class Turret {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Turret() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double kV() { return MINE.kV().value(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }
    }

    /** The shipped shooter, per flywheel. Speeds in wheel rotations; kV per wheel rotation. */
    public static final class Shooter {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Shooter() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double kV() { return MINE.kV().value(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }
    }

    /** The shipped intake pivot. Speeds in degrees. */
    public static final class IntakePivot {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private IntakePivot() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double maxVelocity() { return MINE.cruise().value(); }

        public static double maxAcceleration() { return MINE.acceleration().value(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }

        public static double kGSuggestion() { return MINE.kGSuggestion(); }
    }

    /** The shipped intake roller. Speeds are motor-shaft rotations. */
    public static final class IntakeRoller {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private IntakeRoller() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }

        /** The key of the limit that a jammed roller pins at. */
        public static String appliedCurrentLimitKey() { return MINE.appliedCurrentLimit().key(); }

        /** The jam threshold, amps: typed, or a fraction of the limit the roller runs. */
        public static double stallCurrent() { return MINE.stallCurrent().value(); }
    }

    /** The shipped indexer roller. */
    public static final class Indexer {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Indexer() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }
    }

    /** The shipped climber winch. Speeds in mechanism rotations. */
    public static final class Climber {
        private static final MechanismValues MINE = named(MethodHandles.lookup().lookupClass());

        private Climber() {}

        public static Motor motor() { return MINE.motor(); }

        public static DCMotor dcMotor() { return MINE.dcMotor(); }

        /** True when the TalonFX requests ask for FOC (Phoenix Pro, and a motor with an FOC curve). */
        public static boolean foc() { return MINE.foc(); }

        public static double freeSpeed() { return MINE.freeSpeed(); }

        public static double supplyCurrentLimit() { return MINE.supplyCurrentLimit().value(); }

        public static double statorCurrentLimit() { return MINE.statorCurrentLimit().value(); }
    }
}
