package frc.robot.hardware;

import java.math.BigDecimal;
import java.math.MathContext;
import java.math.RoundingMode;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import frc.robot.hardware.HardwareValidation.LiveRange;
import frc.robot.hardware.Resolved.MechanismValues;
import frc.robot.hardware.Resolved.Value;

/**
 * The live ranges of every tunable whose default is resolved (typed or AUTO),
 * in one table, so the subsystem that declares the tunable and the boot check
 * that holds the default to its range read the same two numbers.
 *
 * <p>The key, the label, the unit, the step, and the description of each
 * tunable stay where they were, in its subsystem. Only the range lives here,
 * because some ranges move with the hardware: frc-tuning/1.1 lets an entry's
 * {@code min} and {@code max} move, never its key.
 *
 * <ul>
 *   <li>{@link Rule#FIXED}: the declared range, for every robot.</li>
 *   <li>{@link Rule#KV}: the top grows to {@link #KV_HEADROOM} times the derived
 *       kV (rounded up to two significant figures) when that is above the
 *       declared top, so a team that runs SysId can enter what it measures.
 *       Load and friction only raise a measured kV above the physics value.</li>
 *   <li>{@link Rule#MECHANISM_CURRENT}: the top drops to the motor family's
 *       mechanism ceiling when the family has one (a NEO 550 is capped at 30 A).</li>
 *   <li>{@link Rule#SWERVE_DRIVE_CURRENT} and {@link Rule#SWERVE_STEER_CURRENT}:
 *       the top is the fitted motor's swerve ceiling (120 A on a Kraken drive,
 *       80 A on a NEO).</li>
 * </ul>
 */
public final class LiveRanges {

    private LiveRanges() {}

    /** How a range follows the hardware. */
    public enum Rule { FIXED, KV, MECHANISM_CURRENT, SWERVE_DRIVE_CURRENT, SWERVE_STEER_CURRENT }

    /** The derived kV may be this many times too low before the range stops a measured value. */
    public static final double KV_HEADROOM = 2.0;

    /**
     * One tunable's declared range.
     *
     * @param key the tunable key, which is also the resolved value's key
     * @param min the bottom of the range, for every robot
     * @param max the declared top (the swerve current rules ignore it and use the motor's ceiling)
     */
    public record Declared(String key, double min, double max, Rule rule) {}

    private static final List<Declared> DECLARED = List.of(
        new Declared("Elevator/kV", 0.0, 1.0, Rule.KV),
        new Declared("Elevator/MaxVelocity", 2.0, 80.0, Rule.FIXED),
        new Declared("Elevator/MaxAcceleration", 5.0, 400.0, Rule.FIXED),
        new Declared("Elevator/SupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Elevator/StatorCurrentLimit", 15.0, 120.0, Rule.FIXED),

        new Declared("Arm/kV", 0.0, 5.0, Rule.KV),
        new Declared("Arm/MaxVelocity", 10.0, 720.0, Rule.FIXED),
        new Declared("Arm/MaxAcceleration", 20.0, 2000.0, Rule.FIXED),
        new Declared("Arm/SupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Arm/StatorCurrentLimit", 15.0, 120.0, Rule.FIXED),

        new Declared("Wrist/kV", 0.0, 5.0, Rule.KV),
        new Declared("Wrist/MaxVelocity", 10.0, 900.0, Rule.FIXED),
        new Declared("Wrist/MaxAcceleration", 20.0, 3000.0, Rule.FIXED),
        new Declared("Wrist/SupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Wrist/StatorCurrentLimit", 15.0, 80.0, Rule.FIXED),

        new Declared("EndEffector/SupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("EndEffector/StatorCurrentLimit", 15.0, 80.0, Rule.FIXED),

        new Declared("Turret/kV", 0.0, 5.0, Rule.KV),
        new Declared("Turret/SupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Turret/StatorCurrentLimit", 15.0, 80.0, Rule.FIXED),

        new Declared("Shooter/kV", 0.0, 0.5, Rule.KV),
        new Declared("Shooter/SupplyCurrentLimit", 10.0, 80.0, Rule.MECHANISM_CURRENT),
        new Declared("Shooter/StatorCurrentLimit", 20.0, 120.0, Rule.FIXED),

        new Declared("Intake/PivotMaxVelocity", 20.0, 900.0, Rule.FIXED),
        new Declared("Intake/PivotMaxAcceleration", 40.0, 3000.0, Rule.FIXED),
        new Declared("Intake/PivotSupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Intake/PivotStatorCurrentLimit", 15.0, 100.0, Rule.FIXED),
        new Declared("Intake/RollerSupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Intake/RollerStatorCurrentLimit", 15.0, 100.0, Rule.FIXED),
        new Declared("Intake/StallCurrent", 10.0, 80.0, Rule.FIXED),

        new Declared("Indexer/SupplyCurrentLimit", 10.0, 60.0, Rule.MECHANISM_CURRENT),
        new Declared("Indexer/StatorCurrentLimit", 15.0, 80.0, Rule.FIXED),

        new Declared("Climber/SupplyCurrentLimit", 20.0, 80.0, Rule.MECHANISM_CURRENT),
        new Declared("Climber/StatorCurrentLimit", 20.0, 120.0, Rule.FIXED),

        // The swerve current tops are the fitted motor's ceiling; the declared
        // top is the shipped Kraken's, for reference only.
        new Declared("Swerve/DriveKv", 0.0, 0.5, Rule.KV),
        new Declared("Swerve/DriveCurrentLimit", 20.0, 120.0, Rule.SWERVE_DRIVE_CURRENT),
        new Declared("Swerve/SteerCurrentLimit", 10.0, 60.0, Rule.SWERVE_STEER_CURRENT));

    /** Every declared range, in table order. */
    public static List<Declared> declared() {
        return DECLARED;
    }

    /** The declared range for {@code key}, or null when the table has none. */
    public static Declared declared(String key) {
        for (Declared d : DECLARED) {
            if (d.key().equals(key)) {
                return d;
            }
        }
        return null;
    }

    /** Every range, for the hardware a resolution describes. */
    public static List<LiveRange> of(Resolved r) {
        List<LiveRange> out = new ArrayList<>();
        for (Declared d : DECLARED) {
            out.add(new LiveRange(d.key(), d.min(), top(r, d)));
        }
        return out;
    }

    private static final class Holder {
        static final Map<String, LiveRange> SHIPPED = shipped();

        private static Map<String, LiveRange> shipped() {
            Map<String, LiveRange> out = new LinkedHashMap<>();
            for (LiveRange range : of(Resolved.shipped())) {
                out.put(range.key(), range);
            }
            return out;
        }
    }

    /** The shipped robot's range for {@code key}. */
    public static LiveRange shipped(String key) {
        LiveRange range = Holder.SHIPPED.get(key);
        if (range == null) {
            throw new IllegalArgumentException("LiveRanges has no entry for " + key);
        }
        return range;
    }

    /** The bottom of the shipped robot's range for {@code key}. */
    public static double min(String key) {
        return shipped(key).min();
    }

    /** The top of the shipped robot's range for {@code key}. */
    public static double max(String key) {
        return shipped(key).max();
    }

    private static double top(Resolved r, Declared d) {
        switch (d.rule()) {
            case KV: {
                Value v = r.value(d.key());
                double derived = v == null ? Double.NaN : v.derived();
                return Double.isFinite(derived) && derived > 0.0
                    ? Math.max(d.max(), roundUp(KV_HEADROOM * derived)) : d.max();
            }
            case MECHANISM_CURRENT: {
                MechanismValues m = r.mechanismFor(d.key());
                if (m == null || m.motor() == null || m.motor() == Motor.AUTO) {
                    return d.max();
                }
                double ceiling = m.motor().currentLimits().mechanismCeiling();
                return Double.isFinite(ceiling) ? Math.min(d.max(), ceiling) : d.max();
            }
            case SWERVE_DRIVE_CURRENT: {
                Motor drive = r.swerve().driveMotor();
                return drive == null || drive == Motor.AUTO || !drive.isDriveMotor()
                    ? d.min() : drive.currentLimits().swerveDriveCeiling();
            }
            case SWERVE_STEER_CURRENT: {
                Motor steer = r.swerve().steerMotor();
                return steer == null || steer == Motor.AUTO ? d.min() : steer.currentLimits().swerveSteerCeiling();
            }
            default:
                return d.max();
        }
    }

    /** Rounds up to two significant figures: 14.25 to 15, 0.2374 to 0.24. */
    static double roundUp(double v) {
        return new BigDecimal(v).round(new MathContext(2, RoundingMode.CEILING)).doubleValue();
    }

    /** True when {@code key} has a range here. */
    public static boolean has(String key) {
        return declared(key) != null;
    }
}
