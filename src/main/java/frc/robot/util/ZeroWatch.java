package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants;

/**
 * Notices that a motor controller forgot where its mechanism is.
 *
 * <p>These mechanisms count from where they stood at power-up. When a motor
 * controller loses power for a moment (a loose connector, a breaker that resets), it
 * comes back counting from zero while the robot code runs on. A raised elevator then
 * reads 0, and the next command drives it far too high, past soft limits that moved
 * with the same wrong zero.
 *
 * <p>A CAN wire that is loose for a moment can look the same: when the mechanism really
 * moved more than a quarter of its travel meanwhile (it sank, or somebody pushed it), it
 * is switched off too. That is on purpose, because nobody can tell the two apart.
 *
 * <p>Once that happens the mechanism stays switched off, with an alert that names it.
 * Only a person can say where it really is. There is one exception: when the controller
 * reported no restart and the reading jumps back to where it was, only the reading was
 * wrong for a moment, and the mechanism works again. A controller that counts from a wrong
 * zero cannot jump back.
 */
public final class ZeroWatch {

    // More than this part of the travel in one 20 ms loop is not a movement. A loop that
    // took longer gets as much more.
    private static final double IMPOSSIBLE_STEP = 0.25;
    // After a restart that the controller reports itself, a small step is enough.
    private static final double SMALL_STEP = 0.02;
    // The report and the wrong position do not arrive in the same loop: watch this long.
    private static final int LOOPS_AFTER_RESTART = 10;
    private static final double STEP_BEFORE_REPORT_SEC = 0.5;

    private final Alert alert;
    private double last = Double.NaN;
    private double lastTime;
    private boolean wasConnected;
    private boolean lost;
    private double beforeJump = Double.NaN; // set while a jump is the only reason for "lost"
    private boolean zeroedByCode;

    private int loopsToJudge = 0;
    private double beforeRestart; // the last position before the report
    private double steppedToZeroAt = Double.NEGATIVE_INFINITY; // a small step that ended near 0

    public ZeroWatch(String mechanism) {
        alert = new Alert("The " + mechanism + " is switched off: its motor controller lost power, or sent nothing at "
            + "startup, so nobody knows where the " + mechanism + " is. Check its power and CAN wires. Then put the "
            + mechanism + " in its start position, and turn the robot off and on.", AlertType.kError);
    }

    /**
     * Call once per loop, right after the inputs were read.
     *
     * @param connected    whether the controller answers; its position counts only then
     * @param restarted    true in the one loop in which it reports that it restarted
     * @param noZeroAtBoot true when it sent no position at startup, so its zero was never set
     * @param position     where it says the mechanism is
     * @param travel       the whole travel, in the same units
     */
    public void update(boolean connected, boolean restarted, boolean noZeroAtBoot, double position, double travel) {
        double now = Timer.getTimestamp();
        if (noZeroAtBoot && !zeroedByCode) {
            lost = true;
            beforeJump = Double.NaN;
        }
        if (restarted && !Double.isNaN(last)) {
            if (loopsToJudge == 0) {
                beforeRestart = last;
            }
            loopsToJudge = LOOPS_AFTER_RESTART;
            lost |= now - steppedToZeroAt <= STEP_BEFORE_REPORT_SEC; // the position was faster than the report
            beforeJump = Double.NaN; // it was a restart, not a wrong reading
        }
        if (connected) {
            if (!Double.isNaN(last)) {
                double step = Math.abs(position - last);
                // After a gap in the answers nothing is known about the time between, so that
                // counts as one loop.
                double loops = wasConnected ? Math.max(1.0, (now - lastTime) / Constants.LOOP_PERIOD_SECS) : 1.0;
                if (lost) {
                    if (step > IMPOSSIBLE_STEP * travel && Math.abs(position - beforeJump) <= IMPOSSIBLE_STEP * travel) {
                        lost = false;
                        beforeJump = Double.NaN;
                    }
                } else if (step > IMPOSSIBLE_STEP * travel * loops) {
                    lost = true;
                    beforeJump = last;
                }
                if (step > SMALL_STEP * travel && Math.abs(position) <= SMALL_STEP * travel) {
                    steppedToZeroAt = now;
                }
            }
            if (loopsToJudge > 0) {
                loopsToJudge--;
                // A mechanism that really moves goes on from where it was. One that lost
                // its zero is suddenly near 0.
                if (Math.abs(position - beforeRestart) > SMALL_STEP * travel
                        && (Math.abs(position) <= SMALL_STEP * travel
                            || Math.abs(position - last) > SMALL_STEP * travel * 2.0)) {
                    lost = true;
                    beforeJump = Double.NaN;
                }
            }
            last = position;
            alert.set(lost); // a motor that is not there at all has its own alert
        }
        wasConnected = connected;
        lastTime = now;
    }

    /** True while nobody knows where the mechanism is: it must not get power. */
    public boolean isLost() { return lost; }

    /** The code set the position on purpose, at a hard stop for example. */
    public void zeroed() {
        lost = false;
        beforeJump = Double.NaN;
        zeroedByCode = true;
        loopsToJudge = 0;
        steppedToZeroAt = Double.NEGATIVE_INFINITY;
        last = Double.NaN;
        alert.set(false);
    }
}
