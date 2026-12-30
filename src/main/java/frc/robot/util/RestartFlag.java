package frc.robot.util;

/**
 * Turns a "has restarted" flag that stays up until it is cleared into one report.
 * The flag is up after every power-up of the robot too, and that is not a restart: only
 * a flag that was down before counts.
 */
public final class RestartFlag {

    private boolean wasUp = true;

    /** Call once per loop with the flag. True only in the loop in which it goes up. */
    public boolean goesUp(boolean up) {
        boolean goesUp = up && !wasUp;
        wasUp = up;
        return goesUp;
    }
}
