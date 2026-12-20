package frc.robot.hardware;

import java.util.function.IntFunction;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

/**
 * The motor catalog. A team never edits this file: it picks a motor in
 * {@code Constants.Hardware} and everything that depends on the motor (the IO
 * class, the {@link DCMotor} model, the free speed, the kV seed, and the
 * current-limit defaults) follows from the entry.
 *
 * <p>The electrical numbers are not typed here. Each entry points at WPILib's
 * own {@link DCMotor} factory (WPILib's dyno curves, not marketing figures), so
 * the table exists in exactly one place. The FOC factory is used only when
 * {@code Constants.Hardware.PHOENIX_PRO} is true, and only for TalonFX motors.
 *
 * <p>The current-limit defaults are the template's existing defaults, moved
 * from per-block typed numbers into one table per motor (see
 * {@link CurrentLimits}). Rows marked "template default" have no vendor
 * guidance behind them, only the template's value, and the startup log says so.
 */
public enum Motor {
    KRAKEN_X60(Controller.TALONFX, DCMotor::getKrakenX60, DCMotor::getKrakenX60Foc,
        "krakenX60", "krakenX60FOC",
        new CurrentLimits(90.0, 120.0, 40.0, 60.0, 40.0, 60.0, Double.NaN, false)),
    KRAKEN_X44(Controller.TALONFX, DCMotor::getKrakenX44, DCMotor::getKrakenX44Foc,
        null, null,
        new CurrentLimits(90.0, 120.0, 40.0, 60.0, 40.0, 60.0, Double.NaN, true)),
    FALCON_500(Controller.TALONFX, DCMotor::getFalcon500, DCMotor::getFalcon500Foc,
        "falcon500", "falcon500FOC",
        new CurrentLimits(90.0, 120.0, 40.0, 60.0, 40.0, 60.0, Double.NaN, true)),
    NEO(Controller.SPARK_MAX, DCMotor::getNEO, null,
        "NEO", null,
        new CurrentLimits(60.0, 80.0, 40.0, 60.0, 40.0, 60.0, 80.0, false)),
    NEO_2(Controller.SPARK_MAX, Motor::neo2, null,
        null, null,
        new CurrentLimits(60.0, 80.0, 40.0, 60.0, 40.0, 60.0, 80.0, false)),
    NEO_VORTEX(Controller.SPARK_FLEX, DCMotor::getNeoVortex, null,
        "vortex", null,
        new CurrentLimits(60.0, 80.0, 40.0, 60.0, 40.0, 60.0, 80.0, true)),
    NEO_550(Controller.SPARK_MAX, DCMotor::getNeo550, null,
        null, null,
        new CurrentLimits(Double.NaN, Double.NaN, 20.0, 30.0, 20.0, 30.0, 30.0, true)),
    /** "Work it out". Legal only in a field whose comment says so (STEER_MOTOR). */
    AUTO(null, null, null, null, null, null);

    /**
     * REV NEO 2.0. WPILib 2026 has no model for it, so this is WPILib 2027's
     * {@code DCMotor.getNeo2} (wpimath 2027.1-1.0-beta), the same numbers the
     * 2027 template reads: 12 V, 3.75 N m stall torque, 150 A stall current,
     * 1.8 A free current, 5676 rpm free speed. Replace it with WPILib's own
     * factory when a 2026 release adds one.
     */
    private static DCMotor neo2(int count) {
        return new DCMotor(12.0, 3.75, 150.0, 1.8, Units.rotationsPerMinuteToRadiansPerSecond(5676.0), count);
    }

    /**
     * Current-limit defaults and ceilings, in amps, for one motor family.
     *
     * @param swerveDrive        swerve drive default: TalonFX stator, SPARK smart limit.
     *                           NaN when the motor is not a drive motor (NEO 550).
     * @param swerveDriveCeiling the top of the live Swerve/DriveCurrentLimit range.
     * @param swerveSteer        swerve steer default (TalonFX stator, SPARK smart limit).
     * @param swerveSteerCeiling the top of the live Swerve/SteerCurrentLimit range.
     * @param mechanismSupply    mechanism supply default on a TalonFX; on a SPARK this
     *                           is the smart limit, which the SPARK IOs take from the
     *                           supply field at construction and on every live edit.
     * @param mechanismStator    mechanism stator default. Applied only by the TalonFX
     *                           IOs; a SPARK has one smart limit, so on a SPARK this
     *                           only keeps the shared stator key's default finite.
     * @param mechanismCeiling   the highest supply (smart) limit a team may type for a
     *                           mechanism. NaN means "the live range's own maximum",
     *                           which is what the TalonFX mechanisms use today.
     * @param templateDefault    true when no vendor guidance backs these numbers.
     */
    public record CurrentLimits(double swerveDrive, double swerveDriveCeiling,
        double swerveSteer, double swerveSteerCeiling,
        double mechanismSupply, double mechanismStator, double mechanismCeiling,
        boolean templateDefault) {}

    private final Controller controller;
    private final IntFunction<DCMotor> factory;
    private final IntFunction<DCMotor> focFactory;
    private final String pathPlannerName;
    private final String pathPlannerFocName;
    private final CurrentLimits currentLimits;

    Motor(Controller controller, IntFunction<DCMotor> factory, IntFunction<DCMotor> focFactory,
            String pathPlannerName, String pathPlannerFocName, CurrentLimits currentLimits) {
        this.controller = controller;
        this.factory = factory;
        this.focFactory = focFactory;
        this.pathPlannerName = pathPlannerName;
        this.pathPlannerFocName = pathPlannerFocName;
        this.currentLimits = currentLimits;
    }

    /** True for {@link #AUTO}. */
    public boolean isAuto() { return this == AUTO; }

    /** The controller this motor runs on, or null for {@link #AUTO}. */
    public Controller controller() { return controller; }

    /** True when WPILib has an FOC curve for this motor (TalonFX motors only). */
    public boolean hasFoc() { return focFactory != null; }

    /**
     * The WPILib model for {@code count} of these motors on one gearbox. The FOC
     * curve is used only when {@code foc} is true and the motor has one.
     */
    public DCMotor dcMotor(int count, boolean foc) {
        if (factory == null) {
            throw new IllegalStateException("Motor.AUTO has no motor model; resolve it first");
        }
        return (foc && focFactory != null) ? focFactory.apply(count) : factory.apply(count);
    }

    /** Free speed in rotations per second, on the FOC curve when {@code foc} applies. */
    public double freeSpeedRps(boolean foc) {
        return dcMotor(1, foc).freeSpeedRadPerSec / (2.0 * Math.PI);
    }

    /** Free speed in rpm, on the FOC curve when {@code foc} applies. */
    public double freeSpeedRpm(boolean foc) {
        return freeSpeedRps(foc) * 60.0;
    }

    /**
     * The motor name PathPlanner's GUI writes in settings.json "driveMotorType",
     * or null when the GUI has no name for this motor (Kraken X44, NEO 2.0, NEO
     * 550). The FOC names are used only when {@code foc} applies.
     */
    public String pathPlannerName(boolean foc) {
        return (foc && pathPlannerFocName != null) ? pathPlannerFocName : pathPlannerName;
    }

    /** The current-limit defaults and ceilings for this motor family. */
    public CurrentLimits currentLimits() {
        if (currentLimits == null) {
            throw new IllegalStateException("Motor.AUTO has no current limits; resolve it first");
        }
        return currentLimits;
    }

    /** True when the motor can drive a swerve wheel (it has a drive current default). */
    public boolean isDriveMotor() {
        return currentLimits != null && Double.isFinite(currentLimits.swerveDrive());
    }

    /** "Kraken X60", for log lines. */
    public String displayName() {
        switch (this) {
            case KRAKEN_X60: return "Kraken X60";
            case KRAKEN_X44: return "Kraken X44";
            case FALCON_500: return "Falcon 500";
            case NEO: return "NEO";
            case NEO_2: return "NEO 2.0";
            case NEO_VORTEX: return "NEO Vortex";
            case NEO_550: return "NEO 550";
            default: return "AUTO";
        }
    }
}
