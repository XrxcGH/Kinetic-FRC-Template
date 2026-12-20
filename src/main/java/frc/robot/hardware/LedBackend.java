package frc.robot.hardware;

/** The LED backends. */
public enum LedBackend {
    /** CTRE CANdle: 8 LEDs on the board, then the strip. */
    CANDLE(VendorLibrary.PHOENIX6, 8),
    /** WPILib {@code AddressableLED} with {@code LEDPattern}: the strip only. */
    ADDRESSABLE(null, 0),
    NONE(null, 0);

    private final VendorLibrary library;
    private final int onboardLeds;

    LedBackend(VendorLibrary library, int onboardLeds) {
        this.library = library;
        this.onboardLeds = onboardLeds;
    }

    /** The vendordep this backend needs, or null when it needs none. */
    public VendorLibrary library() { return library; }

    /** LEDs built into the controller, addressed before the strip. */
    public int onboardLeds() { return onboardLeds; }
}
