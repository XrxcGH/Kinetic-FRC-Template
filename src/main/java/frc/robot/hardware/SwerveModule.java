package frc.robot.hardware;

import java.util.EnumSet;
import java.util.Set;

/**
 * Swerve module presets. A preset supplies the steer ratio, the nominal wheel
 * diameter, the drive ratios it offers, the motors it holds, the usual steer
 * motor for a drive motor family, and the default absolute encoder.
 *
 * <p>The policy, by {@link DataStatus}: a CONFIRMED value is supplied. A
 * PRINTED or UNCONFIRMED value is not supplied: the field is input-required,
 * and validation fails while it is left AUTO. No preset supplies a motor
 * inversion. An inversion depends on how each wheel was pointed when it was
 * zeroed, which a preset cannot know, so the calibration routine measures it.
 * {@link #expectedSteerInverted()} is a cross-check only.
 *
 * <p>The motor lists are in two tiers. A motor the module cannot hold is a
 * validation error. A motor the module holds but its maker does not list is a
 * warning. Only the error tier is a hard claim, and it is kept narrow: a NEO
 * 550 cannot drive a wheel, and a MAXSwerve steers only with a NEO 550.
 */
public enum SwerveModule {
    SDS_MK4I(150.0 / 7.0, DataStatus.CONFIRMED, inches(4.0), DataStatus.CONFIRMED,
        AbsEncoder.CANCODER, Boolean.TRUE, false, 50.0 / 14.0),
    SDS_MK4N(18.75, DataStatus.CONFIRMED, inches(4.0), DataStatus.CONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Wheel diameter back-solved from SDS's speed table. Steer ratio from the MK5n page. */
    SDS_MK5N(287.0 / 11.0, DataStatus.CONFIRMED, inches(4.0), DataStatus.CONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Steer ratio UNCONFIRMED: SDS's MK5i page says 26, the MK5n says 287/11. Type it. */
    SDS_MK5I(Double.NaN, DataStatus.UNCONFIRMED, inches(4.0), DataStatus.CONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /**
     * REV MAXSwerve. The robot does not need a steer ratio (REV's steer loop runs
     * on the output encoder), but the simulator's steer plant does, and REV
     * publishes none, so it is typed. The absolute encoder reads inverted,
     * because the output turns opposite the steer motor (REV's template).
     */
    REV_MAXSWERVE(Double.NaN, DataStatus.UNCONFIRMED, inches(3.0), DataStatus.CONFIRMED,
        AbsEncoder.SPARK_DATA_PORT, null, true, Double.NaN),
    /** Printed tables only (396/35 steer, 4 in wheel); runs as CUSTOM until checked. */
    WCP_SWERVE_X(Double.NaN, DataStatus.PRINTED, Double.NaN, DataStatus.PRINTED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Printed tables only (468/35 steer); runs as CUSTOM until checked. */
    WCP_SWERVE_X_FLIPPED(Double.NaN, DataStatus.PRINTED, Double.NaN, DataStatus.UNCONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Printed tables only (12.1 steer); runs as CUSTOM until checked. */
    WCP_SWERVE_X2(Double.NaN, DataStatus.PRINTED, Double.NaN, DataStatus.UNCONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    WCP_SWERVE_XS(Double.NaN, DataStatus.UNCONFIRMED, Double.NaN, DataStatus.UNCONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Printed steer ratio 25.9; runs as CUSTOM until checked. */
    WCP_SWERVE_X2S(Double.NaN, DataStatus.PRINTED, Double.NaN, DataStatus.UNCONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Printed steer ratio 25; runs as CUSTOM until checked. */
    THRIFTY(Double.NaN, DataStatus.PRINTED, Double.NaN, DataStatus.UNCONFIRMED,
        AbsEncoder.CANCODER, null, false, Double.NaN),
    /** Everything typed, including the absolute encoder. */
    CUSTOM(Double.NaN, DataStatus.TYPED, Double.NaN, DataStatus.TYPED,
        null, null, false, Double.NaN);

    /** How far a preset value can be trusted. Only CONFIRMED values are supplied. */
    public enum DataStatus { CONFIRMED, PRINTED, UNCONFIRMED, TYPED }

    private final double steerRatio;
    private final DataStatus steerRatioStatus;
    private final double nominalWheelDiameterMeters;
    private final DataStatus wheelStatus;
    private final AbsEncoder defaultEncoder;
    private final Boolean expectedSteerInverted;
    private final boolean absEncoderInverted;
    private final double couplingRatio;

    SwerveModule(double steerRatio, DataStatus steerRatioStatus,
            double nominalWheelDiameterMeters, DataStatus wheelStatus,
            AbsEncoder defaultEncoder, Boolean expectedSteerInverted,
            boolean absEncoderInverted, double couplingRatio) {
        this.steerRatio = steerRatio;
        this.steerRatioStatus = steerRatioStatus;
        this.nominalWheelDiameterMeters = nominalWheelDiameterMeters;
        this.wheelStatus = wheelStatus;
        this.defaultEncoder = defaultEncoder;
        this.expectedSteerInverted = expectedSteerInverted;
        this.absEncoderInverted = absEncoderInverted;
        this.couplingRatio = couplingRatio;
    }

    private static double inches(double in) { return in * 0.0254; }

    /** Steer motor turns per wheel turn, or NaN when it must be typed. */
    public double steerRatio() { return steerRatio; }

    public DataStatus steerRatioStatus() { return steerRatioStatus; }

    /** The wheel's nominal diameter in meters, or NaN when it must be typed. A measured value should override it. */
    public double nominalWheelDiameterMeters() { return nominalWheelDiameterMeters; }

    public DataStatus wheelStatus() { return wheelStatus; }

    /** The absolute encoder this module ships with, or null when it must be typed ({@link #CUSTOM}). */
    public AbsEncoder defaultEncoder() { return defaultEncoder; }

    /**
     * The steer inversion this module usually measures, or null when none is
     * known. A cross-check only: it raises a warning when a measurement
     * disagrees and never overrides the measurement.
     */
    public Boolean expectedSteerInverted() { return expectedSteerInverted; }

    /** True when the module's absolute encoder reads opposite the steer motor (MAXSwerve). */
    public boolean absEncoderInverted() { return absEncoderInverted; }

    /**
     * Drive-motor turns per steer turn that leak into the wheel (coupling), or
     * NaN when unknown. Not used in this pass; only MK4i's first stage (50/14)
     * is known.
     */
    public double couplingRatio() { return couplingRatio; }

    /** The drive ratios this module offers. {@link ModuleRatio#CUSTOM} is always allowed. */
    public Set<ModuleRatio> ratios() {
        switch (this) {
            case SDS_MK4I:
                return EnumSet.of(ModuleRatio.L1, ModuleRatio.L2, ModuleRatio.L3,
                    ModuleRatio.L1_PLUS, ModuleRatio.L2_PLUS, ModuleRatio.L3_PLUS, ModuleRatio.CUSTOM);
            case SDS_MK4N:
                return EnumSet.of(ModuleRatio.L1_PLUS, ModuleRatio.L2_PLUS, ModuleRatio.L3_PLUS,
                    ModuleRatio.CUSTOM);
            case SDS_MK5N:
            case SDS_MK5I:
                return EnumSet.of(ModuleRatio.R1, ModuleRatio.R2, ModuleRatio.R3, ModuleRatio.CUSTOM);
            case REV_MAXSWERVE:
                return EnumSet.of(ModuleRatio.MAXSWERVE_12T, ModuleRatio.MAXSWERVE_13T,
                    ModuleRatio.MAXSWERVE_14T, ModuleRatio.CUSTOM);
            default:
                return EnumSet.of(ModuleRatio.CUSTOM);
        }
    }

    /** True when the module has catalog ratios (it is not CUSTOM-only). */
    public boolean hasCatalogRatios() { return ratios().size() > 1; }

    /** False when the module physically cannot drive its wheel with this motor (an error). */
    public boolean holdsDrive(Motor motor) {
        return motor != Motor.AUTO && motor.isDriveMotor();
    }

    /** False when the module physically cannot steer with this motor (an error). */
    public boolean holdsSteer(Motor motor) {
        if (motor == Motor.AUTO) {
            return false;
        }
        switch (this) {
            case REV_MAXSWERVE:
                return motor == Motor.NEO_550;
            case CUSTOM:
                return true;
            default:
                return motor != Motor.NEO_550;
        }
    }

    /** True when the module's maker lists this drive motor (otherwise a warning). */
    public boolean listsDrive(Motor motor) {
        switch (this) {
            case SDS_MK4I:
            case SDS_MK4N:
            case SDS_MK5N:
            case SDS_MK5I:
                return motor == Motor.KRAKEN_X60 || motor == Motor.FALCON_500
                    || motor == Motor.NEO || motor == Motor.NEO_VORTEX;
            case REV_MAXSWERVE:
                return motor == Motor.NEO || motor == Motor.NEO_2 || motor == Motor.NEO_VORTEX;
            default:
                return holdsDrive(motor);
        }
    }

    /** True when the module's maker lists this steer motor (otherwise a warning). */
    public boolean listsSteer(Motor motor) {
        switch (this) {
            case SDS_MK4I:
            case SDS_MK4N:
                return motor == Motor.KRAKEN_X60 || motor == Motor.FALCON_500 || motor == Motor.NEO;
            case SDS_MK5N:
            case SDS_MK5I:
                return motor == Motor.KRAKEN_X60 || motor == Motor.KRAKEN_X44 || motor == Motor.NEO;
            default:
                return holdsSteer(motor);
        }
    }

    /**
     * The usual steer motor for a drive motor, which is what
     * {@code STEER_MOTOR = AUTO} resolves to: a NEO 550 on a MAXSwerve, else a
     * Kraken X60 beside a TalonFX drive and a NEO beside a SPARK drive.
     */
    public Motor defaultSteer(Motor driveMotor) {
        if (this == REV_MAXSWERVE) {
            return Motor.NEO_550;
        }
        if (driveMotor == null || driveMotor == Motor.AUTO) {
            return Motor.AUTO;
        }
        return driveMotor.controller().isSpark() ? Motor.NEO : Motor.KRAKEN_X60;
    }
}
