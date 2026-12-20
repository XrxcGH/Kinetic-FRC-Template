package frc.robot.hardware;

/**
 * A vendor library (vendordep) that a backend needs. Catalog entries name the
 * library they depend on, so validation can say "LEDS = CANDLE needs Phoenix6
 * in vendordeps/" instead of failing later with a ClassNotFoundException.
 *
 * <p>Presence is checked by class name, without loading or initializing the
 * class, so nothing in this package imports a vendor. When the vendor fence
 * lands (design step B14) the marker becomes each vendor's provider class.
 */
public enum VendorLibrary {
    PHOENIX6("Phoenix6", "com.ctre.phoenix6.hardware.TalonFX"),
    REVLIB("REVLib", "com.revrobotics.spark.SparkMax"),
    PHOTONLIB("photonlib", "org.photonvision.PhotonCamera"),
    /** Studica's navX library (Studica-2026.0.0.json). Not shipped in vendordeps/; add it to use a navX. */
    STUDICA("Studica", "com.studica.frc.AHRS");

    private final String displayName;
    private final String markerClass;

    VendorLibrary(String displayName, String markerClass) {
        this.displayName = displayName;
        this.markerClass = markerClass;
    }

    /** The name the vendordep JSON and the error messages use. */
    public String displayName() { return displayName; }

    /** A class that exists only when this vendordep is on the classpath. */
    public String markerClass() { return markerClass; }

    /** True when this library's classes are on the classpath. */
    public boolean isPresent() {
        try {
            Class.forName(markerClass, false, VendorLibrary.class.getClassLoader());
            return true;
        } catch (ClassNotFoundException | LinkageError e) {
            return false;
        }
    }
}
