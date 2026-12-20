package frc.robot.hardware;

/**
 * The motor controller a {@link Motor} runs on. It is always implied by the
 * motor: there is no typed controller field. The cross-fits (a Vortex on a
 * SPARK MAX through REV's adapter, a NEO on a SPARK Flex) would add a selector
 * to every mechanism for a rare case, so they wait for a later catalog entry.
 */
public enum Controller {
    TALONFX(VendorLibrary.PHOENIX6),
    SPARK_MAX(VendorLibrary.REVLIB),
    SPARK_FLEX(VendorLibrary.REVLIB);

    private final VendorLibrary library;

    Controller(VendorLibrary library) {
        this.library = library;
    }

    /** The vendordep this controller's IO classes need. */
    public VendorLibrary library() { return library; }

    /** True for the REV SPARK family (MAX and Flex). */
    public boolean isSpark() { return this == SPARK_MAX || this == SPARK_FLEX; }
}
