package frc.robot.hardware;

/**
 * How a swerve module learns its absolute wheel angle.
 *
 * <p>{@link #CANCODER} is fused into a TalonFX's feedback when
 * {@code PHOENIX_PRO} is true, used as a remote sensor on a TalonFX without
 * Pro, and read once at boot to seed a SPARK's encoder.
 */
public enum AbsEncoder {
    /** The module's usual encoder ({@link SwerveModule#defaultEncoder()}). */
    AUTO(null),
    CANCODER(VendorLibrary.PHOENIX6),
    /** An absolute encoder on a SPARK's data port (MAXSwerve). Needs a SPARK steer controller. */
    SPARK_DATA_PORT(VendorLibrary.REVLIB),
    /** No absolute encoder. Simulation only: a real swerve cannot find its wheel angles. */
    NONE(null);

    private final VendorLibrary library;

    AbsEncoder(VendorLibrary library) {
        this.library = library;
    }

    /** The vendordep this encoder needs, or null when it needs none. */
    public VendorLibrary library() { return library; }
}
