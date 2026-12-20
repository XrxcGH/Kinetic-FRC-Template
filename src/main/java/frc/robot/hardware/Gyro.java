package frc.robot.hardware;

/** The gyro backends. */
public enum Gyro {
    /** CTRE Pigeon 2. Samples at the odometry rate through the Phoenix odometry thread. */
    PIGEON2(VendorLibrary.PHOENIX6, true),
    /**
     * Analog Devices ADIS16470 on the roboRIO's onboard SPI port, through
     * WPILib's {@code ADIS16470_IMU} (no vendordep). One sample per 50 Hz loop.
     */
    ADIS16470(null, false),
    /**
     * Analog Devices ADIS16448 on the roboRIO's MXP SPI port, through WPILib's
     * {@code ADIS16448_IMU} (no vendordep). One sample per 50 Hz loop.
     */
    ADIS16448(null, false),
    /**
     * Studica navX-MXP, navX-Micro, or navX2 on the MXP SPI port, through
     * Studica's vendordep. One sample per 50 Hz loop. The navX3 needs a
     * different Studica library that cannot sit beside this one, so it is not
     * listed.
     */
    NAVX(VendorLibrary.STUDICA, false),
    /**
     * No gyro. The drivetrain integrates its heading from the wheels, which
     * drifts with every scuff and bump; field-relative driving and path autos
     * drift with it.
     */
    NONE(null, false);

    private final VendorLibrary library;
    private final boolean highRate;

    Gyro(VendorLibrary library, boolean highRate) {
        this.library = library;
        this.highRate = highRate;
    }

    /** The vendordep this gyro needs, or null when it needs none. */
    public VendorLibrary library() { return library; }

    /** True when the gyro samples faster than the main loop. */
    public boolean highRate() { return highRate; }
}
