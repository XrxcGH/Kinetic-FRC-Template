package frc.robot.util;

/**
 * A limit switch at the place where a mechanism rests at power-up. It says when the zero may
 * be set again (see Sensors.java, entry 2).
 *
 * <p>The switch alone is no proof: a wire that breaks looks like a pressed switch, or like one
 * that is never pressed. So the mechanism must also have been on its way toward the switch when
 * it closed, and the switch must stay pressed for half a second. By then the mechanism rests on
 * its hard stop. This corrects a count that is a little off, for example after a chain has jumped
 * a tooth. It is not for finding a lost zero. A wire with a loose contact can still look like a
 * switch that was reached, so all corrections together never move the zero by more than
 * {@code within}.
 *
 * <p>A switch closes a little before the hard stop. A count that says that the mechanism is
 * within that distance can be right, so it stays as it is.
 *
 * <p>It corrects one direction only. A mechanism that is farther from the switch than it counts
 * stops before it reaches the switch. {@link #disagrees} finds that, for an alert, and also a
 * count that is too far off to be corrected.
 */
public final class HomeSwitch {
    private static final int LOOPS_TO_REST = 25; // a loose contact is shorter
    private static final int LOOPS_TO_ARRIVE = 50; // 1 s: it can count "there" a little before the switch closes
    private static final int LOOPS_OF_A_BOUNCE = 10; // a switch that opens for so short a time is still the same arrival

    private final boolean normallyOpen;
    private final double start;
    private final double closes;
    private final double within;
    private final boolean below;
    private int loopsPressed = 0;
    private int loopsOpen = 0;
    private boolean arrived = false; // on its way to the switch when it closed
    private double corrected = 0.0; // by all corrections since the code started
    private boolean tooMuch = false;
    private boolean towardSwitch = false; // on its last movement
    private double lastPosition = Double.NaN;
    private int loopsApart = 0;

    /**
     * @param normallyOpen the kind of switch, wired between signal and ground
     * @param start        where the mechanism rests on the switch, in its own units
     * @param closes       how far from {@code start} the switch closes, in the same units
     * @param within       the largest error of the count that it may correct, in the same units
     * @param below        true when the mechanism moves to smaller numbers to reach the switch
     */
    public HomeSwitch(boolean normallyOpen, double start, double closes, double within, boolean below) {
        this.normallyOpen = normallyOpen;
        this.start = start;
        this.closes = closes;
        this.within = within;
        this.below = below;
    }

    /**
     * Call it once in every loop.
     *
     * @param input    what DigitalInput.get() says; an open circuit reads true
     * @param position where the mechanism says it is
     * @return true in the one loop in which the mechanism rests on the switch and its count is wrong.
     *         The caller then sets the position to {@code start}.
     */
    public boolean mustCorrect(boolean input, double position) {
        boolean pressed = normallyOpen ? !input : input;
        if (position != lastPosition) { // otherwise no new reading came, or it stands still
            towardSwitch = below ? position < lastPosition : position > lastPosition; // false in the first loop
        }
        lastPosition = position;
        double off = position - start;
        loopsApart = (pressed ? Math.abs(off) > closes : Math.abs(off) <= closes / 2.0) ? loopsApart + 1 : 0;
        loopsPressed = pressed ? loopsPressed + 1 : 0;
        loopsOpen = pressed ? 0 : loopsOpen + 1;
        if (loopsPressed == 1) {
            arrived |= towardSwitch;
        }
        if (loopsOpen > LOOPS_OF_A_BOUNCE) {
            arrived = false;
        }
        if (loopsPressed != LOOPS_TO_REST || !arrived) {
            return false;
        }
        boolean wrong = Math.abs(off) > closes;
        tooMuch = wrong && Math.abs(corrected + off) > within;
        if (!wrong || tooMuch) {
            return false;
        }
        corrected += off;
        return true;
    }

    /** True when the switch and the count have said different things for a second. Also true when the
     *  corrections together would be too large. */
    public boolean disagrees() { return tooMuch || loopsApart >= LOOPS_TO_ARRIVE; }
}
