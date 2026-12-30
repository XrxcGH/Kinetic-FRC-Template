package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

/**
 * The two ends of a mechanism's travel, which can both be tuned live. When the lower one
 * is typed above the upper one, the last good pair stays in use and an alert says so.
 */
public final class TravelLimits {

    private final LoggedTunableNumber minKnob;
    private final LoggedTunableNumber maxKnob;
    private final String mechanism;
    private final Alert crossedAlert = new Alert("", AlertType.kWarning);
    private double min;
    private double max;

    public TravelLimits(String mechanism, LoggedTunableNumber minKnob, LoggedTunableNumber maxKnob) {
        this.mechanism = mechanism;
        this.minKnob = minKnob;
        this.maxKnob = maxKnob;
        min = minKnob.get();
        max = maxKnob.get();
    }

    /** Call once per loop. True when one of the two numbers was edited. */
    public boolean hasChanged() {
        boolean changed = minKnob.hasChanged() | maxKnob.hasChanged();
        double newMin = minKnob.get();
        double newMax = maxKnob.get();
        boolean good = newMin < newMax;
        if (good) {
            min = newMin;
            max = newMax;
        } else {
            crossedAlert.setText(mechanism + ": the lower travel limit (" + newMin + ") is not below the upper one ("
                + newMax + "). It still uses " + min + " to " + max + ".");
        }
        crossedAlert.set(!good);
        return changed;
    }

    public double min() { return min; }
    public double max() { return max; }
    public double length() { return max - min; }
    public double clamp(double position) { return Math.max(min, Math.min(max, position)); }
}
