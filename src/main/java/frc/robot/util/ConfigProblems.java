package frc.robot.util;

import java.util.HashMap;
import java.util.Map;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

/**
 * Remembers which motors did not take their settings. Such a motor may run without its
 * current limit and its travel limits, although it answers and looks fine.
 */
public final class ConfigProblems {
    private ConfigProblems() {}

    private static final Map<String, Alert> ALERTS = new HashMap<>();

    /** Raises an alert that stays until the robot code restarts. */
    static void report(String device) {
        ALERTS.computeIfAbsent(device, name -> new Alert(name + " did not take its settings, so its current limit and "
            + "travel limits may be missing. Check its power and CAN wires. Then put every mechanism in its start "
            + "position, and turn the whole robot off and on.",
            AlertType.kError)).set(true);
    }

    /** True when a motor runs without the settings it was given. Holds Driver/Ready false. */
    public static boolean any() { return !ALERTS.isEmpty(); }
}
