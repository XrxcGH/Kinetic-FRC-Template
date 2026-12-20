package frc.robot.hardware;

/**
 * The vision backends. The behavior flags that RobotContainer hard-codes today
 * live here, so a backend swap is one constant.
 */
public enum VisionBackend {
    /** Limelight, through the vendored LimelightHelpers (no vendordep). */
    LIMELIGHT(null, false, true),
    PHOTONVISION(VendorLibrary.PHOTONLIB, true, false),
    /** No camera. Vision publishes nothing and odometry runs alone. */
    NONE(null, false, false);

    private final VendorLibrary library;
    private final boolean trustsTheta;
    private final boolean hasCameraStreams;

    VisionBackend(VendorLibrary library, boolean trustsTheta, boolean hasCameraStreams) {
        this.library = library;
        this.trustsTheta = trustsTheta;
        this.hasCameraStreams = hasCameraStreams;
    }

    /** The vendordep this backend needs, or null when it needs none. */
    public VendorLibrary library() { return library; }

    /**
     * True when vision may correct the robot heading. Never on a Limelight: it
     * feeds the robot heading into MegaTag2, so fusing MegaTag2's heading back
     * would let vision correct the heading it consumes.
     */
    public boolean trustsTheta() { return trustsTheta; }

    /** True when the backend serves camera streams the dashboard can show. */
    public boolean hasCameraStreams() { return hasCameraStreams; }
}
