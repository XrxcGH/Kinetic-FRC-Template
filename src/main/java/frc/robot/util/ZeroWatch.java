package frc.robot.util;

import java.util.Arrays;
import java.util.Locale;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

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
 * <p>A controller that sent nothing for more than a second and reports a restart, no later than
 * 5 seconds after that, has lost its zero, whatever it reads. Its mechanism stood at 0 and reads 0 again, but somebody
 * may have moved it by hand in between, for example to reach the loose wire. A shorter gap is
 * judged by what it reads, or a dip of the battery would switch off a mechanism that is down.
 *
 * <p>Once that happens the mechanism stays switched off, with an alert that names it.
 * Only a person can say where it really is. There is one exception: when the controller
 * reported no restart and the reading jumps back to where it was from one normal loop to the
 * next, only the reading was wrong for a moment, and the mechanism works again. After a gap
 * in the answers or a slow loop it stays off: the mechanism may have moved there meanwhile.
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
    // After a gap longer than this and a restart, nobody knows where the mechanism is.
    private static final double LONG_GAP_SEC = 1.0;
    private static final double LONG_GAP_REPORT_SEC = 5.0; // a later report has nothing to do with the gap
    // In a loop longer than this, every mechanism can have reached its zero by itself.
    private static final double LONGEST_JUDGED_LOOPS = 10.0;

    private final Alert alert;
    private final String mechanism;
    private double last = Double.NaN;
    private double lastTime;
    private boolean wasConnected;
    private boolean lost;
    private double beforeJump = Double.NaN; // set while a jump is the only reason for "lost"
    private boolean zeroedByCode;
    // The new position arrives a little after the code set it, and that one jump is no lost zero.
    private static final int LOOPS_AFTER_ZEROED = 5;
    private int loopsToSettle = 0;

    private int loopsToJudge = 0;
    private double beforeRestart; // the last position before the report
    private double lastGapAt = Double.NEGATIVE_INFINITY; // when it did not answer the last time
    private double answeredAt = Double.NaN; // the last time
    private double reportedAt = Double.NEGATIVE_INFINITY; // the last restart
    private double longGapFrom = Double.NaN; // the last long gap, and its end
    private double longGapTo = Double.NaN;
    private double suspectStepAt = Double.NEGATIVE_INFINITY; // a step that only a restart report explains
    private final double[] recentSpeeds = new double[3]; // travel per 20 ms, in the last three loops

    /** @param name the NAME in the IO interface, which {@link BootSeed} gets too */
    public ZeroWatch(String name) {
        mechanism = name.toLowerCase(Locale.ROOT);
        BootSeed.watch(mechanism);
        alert = new Alert("The " + mechanism + " is switched off: its motor controller lost power, or the robot code "
            + "could not trust its position at startup (the console says why), so nobody knows where the " + mechanism
            + " is. Check its power and CAN wires. Then put the "
            + mechanism + " in its start position, and turn the robot off and on.", AlertType.kError);
    }

    /**
     * Call once per loop, right after the inputs were read.
     *
     * @param connected    whether the controller answers; its position counts only then
     * @param restarted    true in the one loop in which it reports that it restarted
     * @param noZeroAtBoot true when {@link BootSeed} could not trust its position at startup
     * @param position     where it says the mechanism is
     * @param velocity     how fast its motor turns it now, in the same units per second
     * @param travel       the whole travel, in the same units
     * @param now          when the position was read, in seconds. Not the time of the loop:
     *                     something slow can come before the reading in the same loop.
     */
    public void update(boolean connected, boolean restarted, boolean noZeroAtBoot, double position, double velocity,
            double travel, double now) {
        boolean usedTwice = BootSeed.isUsedTwice(mechanism);
        boolean unknown = BootSeed.isUnknown(mechanism);
        // BootSeed is asked here too: an IO class can leave out its line, or ask with another name.
        boolean refused = noZeroAtBoot || BootSeed.gaveNoPosition(mechanism);
        if (usedTwice || unknown || refused && !zeroedByCode) { // a new zero does not repair a wrong name
            lost = true;
            beforeJump = Double.NaN;
            if (usedTwice) {
                alert.setText("Two mechanisms use the name \"" + mechanism + "\" in the robot code, so both are switched "
                    + "off. Give the copy a name of its own (README, \"Adding or removing a mechanism\").");
            } else if (unknown) {
                alert.setText("The " + mechanism + " is switched off: its ZeroWatch has another name than its motor has in "
                    + "BootSeed, or its IO class does not ask BootSeed at all. Use the NAME of its IO interface for both, "
                    + "and keep the BootSeed lines (Sensors.java, entry 6).");
            }
        }
        if (!connected) {
            lastGapAt = now;
        } else {
            if (now - answeredAt > LONG_GAP_SEC && !wasConnected) { // false while it has never answered
                longGapFrom = answeredAt;
                longGapTo = now;
            }
            answeredAt = now;
        }
        if (restarted) {
            reportedAt = now;
        }
        // The report comes during the gap, with the first answer, or a little later.
        if (connected && reportedAt > longGapFrom && reportedAt <= longGapTo + LONG_GAP_REPORT_SEC) {
            lost = true;
            beforeJump = Double.NaN;
        }
        if (restarted && !Double.isNaN(last)) {
            if (loopsToJudge == 0) {
                beforeRestart = last;
            }
            loopsToJudge = LOOPS_AFTER_RESTART;
            lost |= now - suspectStepAt <= STEP_BEFORE_REPORT_SEC; // the position was faster than the report
            beforeJump = Double.NaN; // it was a restart, not a wrong reading
        }
        if (connected) {
            if (!Double.isNaN(last)) {
                double step = Math.abs(position - last);
                // After a gap in the answers nothing is known about the time between, so that
                // counts as one loop.
                double loops = wasConnected ? Math.max(1.0, (now - lastTime) / Constants.LOOP_PERIOD_SECS) : 1.0;
                double speed = recentSpeed();
                boolean nearZero = Math.abs(position) <= SMALL_STEP * travel;
                // A slow loop allows a long way, but not to exactly 0 when it was not on its way there.
                // It can also have started in this loop. Then the motor turns fast enough now.
                double motorSpeed = velocity * Constants.LOOP_PERIOD_SECS;
                boolean onItsWayToZero = speed * last < 0.0 && 2.0 * Math.abs(speed) * loops >= Math.abs(last)
                    || loops >= 1.5 && motorSpeed * last < 0.0 && Math.abs(motorSpeed) * loops >= Math.abs(last);
                boolean fellToZero = nearZero && step > IMPOSSIBLE_STEP * travel
                    && loops <= LONGEST_JUDGED_LOOPS && !onItsWayToZero;
                boolean impossible = step > IMPOSSIBLE_STEP * travel * loops || fellToZero;
                if (lost) {
                    if (wasConnected && loops < 1.5 && step > IMPOSSIBLE_STEP * travel
                            && Math.abs(position - beforeJump) <= IMPOSSIBLE_STEP * travel) {
                        lost = false;
                        beforeJump = Double.NaN;
                    }
                } else if (impossible && loopsToSettle > 0) {
                    loopsToSettle = 0;
                } else if (impossible) {
                    lost = true;
                    beforeJump = last;
                }
                // One that moves is already a little past 0 when its new count arrives. So a step
                // toward 0 that its speed does not explain counts too, if a report follows.
                boolean sudden = Math.abs(position) < Math.abs(last)
                    && step > Math.abs(speed) * loops + SMALL_STEP * travel;
                // Nobody saw how it got through a gap in the answers.
                if (step > SMALL_STEP * travel && (nearZero || !wasConnected) || sudden) {
                    suspectStepAt = now;
                }
                System.arraycopy(recentSpeeds, 1, recentSpeeds, 0, recentSpeeds.length - 1);
                recentSpeeds[recentSpeeds.length - 1] = !wasConnected || impossible ? 0.0 : (position - last) / loops;
            }
            if (loopsToJudge > 0) {
                loopsToJudge--;
                // A mechanism that really moves goes on from where it was. One that lost
                // its zero is suddenly near 0.
                if (Math.abs(position - beforeRestart) > SMALL_STEP * travel
                        && (Math.abs(position) <= SMALL_STEP * travel
                            || now - lastGapAt <= STEP_BEFORE_REPORT_SEC // it had no power in the gap
                            || Math.abs(position - last) > SMALL_STEP * travel * 2.0)) {
                    lost = true;
                    beforeJump = Double.NaN;
                }
            }
            loopsToSettle = Math.max(0, loopsToSettle - 1);
            last = position;
            alert.set(lost); // a motor that is not there at all has its own alert
        }
        BootSeed.remember(mechanism, connected ? position : Double.NaN, lost);
        wasConnected = connected;
        lastTime = now;
    }

    /** The fastest of the last three loops, with its sign. One alone can be 0, because no new reading came. */
    private double recentSpeed() {
        double fastest = 0.0;
        for (double speed : recentSpeeds) {
            fastest = Math.abs(speed) > Math.abs(fastest) ? speed : fastest;
        }
        return fastest;
    }

    /** True while nobody knows where the mechanism is: it must not get power. */
    public boolean isLost() { return lost; }

    /** The code set the position on purpose, at a hard stop for example. */
    public void zeroed() {
        lost = false;
        beforeJump = Double.NaN;
        zeroedByCode = true;
        loopsToSettle = LOOPS_AFTER_ZEROED;
        loopsToJudge = 0;
        longGapFrom = Double.NaN;
        suspectStepAt = Double.NEGATIVE_INFINITY;
        Arrays.fill(recentSpeeds, 0.0);
        last = Double.NaN;
        alert.set(false);
    }
}
