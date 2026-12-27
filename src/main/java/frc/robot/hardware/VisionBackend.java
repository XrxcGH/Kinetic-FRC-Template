package frc.robot.hardware;

/**
 * The vision backends. The behavior flags that RobotContainer hard-codes today
 * live here, so a backend swap is one constant.
 */
public enum VisionBackend {
    /** Limelight, through the vendored LimelightHelpers (no vendordep). */
    LIMELIGHT(null, true),
    PHOTONVISION(VendorLibrary.PHOTONLIB, false),
    /** No camera. Vision publishes nothing and odometry runs alone. */
    NONE(null, false);

    private final VendorLibrary library;
    private final boolean hasCameraStreams;

    VisionBackend(VendorLibrary library, boolean hasCameraStreams) {
        this.library = library;
        this.hasCameraStreams = hasCameraStreams;
    }

    /** The vendordep this backend needs, or null when it needs none. */
    public VendorLibrary library() { return library; }

    /** True when the backend serves camera streams the dashboard can show. */
    public boolean hasCameraStreams() { return hasCameraStreams; }
}
