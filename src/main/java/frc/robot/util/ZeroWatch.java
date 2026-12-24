package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;

/**
 * Notices that a motor controller forgot where its mechanism is.
 *
 * <p>These mechanisms count from where they stood at power-up. When a motor
 * controller loses power for a moment (a loose connector, a breaker that resets), it
 * comes back counting from zero while the robot code runs on. A raised elevator then
 * reads 0, and the next command drives it far too high, past soft limits that moved
 * with the same wrong zero.
 *
 * <p>Once that happens the mechanism stays switched off, with an alert that names it.
 * Only a person can say where it really is, so nothing here turns it on again.
 */
public final class ZeroWatch {

    // More than this part of the travel between two loops is not a movement.
    private static final double IMPOSSIBLE_STEP = 0.25;
    // After a restart that the controller reports itself, a small step is enough.
    private static final double STEP_AFTER_RESTART = 0.02;
    // After a slow loop the mechanism may really have gone far.
    private static final double SLOW_LOOP_SEC = 0.1;

    private final Alert alert;
    private double last = Double.NaN;
    private double lastTime;
    private boolean wasConnected;
    private boolean lost;

    public ZeroWatch(String mechanism) {
        alert = new Alert("The " + mechanism + " is switched off: its motor controller restarted and forgot where the "
            + mechanism + " is. Check its power wires. Then put the " + mechanism
            + " in its start position, and turn the robot off and on.", AlertType.kError);
    }

    /**
     * Call once per loop, right after the inputs were read.
     *
     * @param connected whether the controller answers; its position counts only then
     * @param restarted whether it reports that it restarted
     * @param position  where it says the mechanism is
     * @param travel    the whole travel, in the same units
     */
    public void update(boolean connected, boolean restarted, double position, double travel) {
        double now = Timer.getTimestamp();
        if (connected && !Double.isNaN(last)) {
            double step = Math.abs(position - last);
            boolean slowLoop = wasConnected && now - lastTime > SLOW_LOOP_SEC;
            if ((restarted && step > STEP_AFTER_RESTART * travel)
                    || (!slowLoop && step > IMPOSSIBLE_STEP * travel)) {
                lost = true;
                alert.set(true);
            }
        }
        if (connected) {
            last = position;
        }
        wasConnected = connected;
        lastTime = now;
    }

    /** True once the zero was lost, until the robot is turned off or the code zeroes the mechanism. */
    public boolean isLost() { return lost; }

    /** The code set the position on purpose, at a hard stop for example. */
    public void zeroed() {
        lost = false;
        last = Double.NaN;
        alert.set(false);
    }
}
