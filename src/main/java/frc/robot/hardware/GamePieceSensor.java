package frc.robot.hardware;

/**
 * The "has game piece" input that the LEDs read. {@link #NONE} reproduces the
 * template's placeholder (always false). Sensors.java stays the reference
 * catalog; this selects the one sensor the LEDs use.
 */
public enum GamePieceSensor {
    NONE(null),
    /** A beam break on a roboRIO digital input (DIO). */
    DIO_BEAM_BREAK(null),
    /** A CTRE CANrange time-of-flight sensor. */
    CANRANGE(VendorLibrary.PHOENIX6);

    private final VendorLibrary library;

    GamePieceSensor(VendorLibrary library) {
        this.library = library;
    }

    /** The vendordep this sensor needs, or null when it needs none. */
    public VendorLibrary library() { return library; }
}
