package frc.robot.util;

/**
 * A limit switch at the place where a mechanism rests at power-up. It says when the zero may
 * be set again (see Sensors.java, entry 2).
 *
 * <p>The switch alone is no proof: a wire that breaks looks like a pressed switch, or like one
 * that is never pressed. So the mechanism must also be on its way toward the switch, and its
 * count must already say that it is nearly there. This corrects a count that is a little off,
 * for example after a chain has jumped a tooth. It is not for finding a lost zero. A wire with
 * a loose contact can still look like a switch that was reached near the start, so all corrections
 * together never move the zero by more than {@code within}.
 *
 * <p>It corrects one direction only. A mechanism that is farther from the switch than it counts
 * stops before it reaches the switch. {@link #disagrees} finds that, for an alert, and also a
 * count that is too far off to be corrected.
 */
public final class HomeSwitch {
    private static final int LOOPS_TO_ARRIVE = 50; // 1 s: it counts "nearly there" a little before the switch
    private static final int LOOPS_TO_BELIEVE = 3; // a loose contact is often shorter

    private final boolean normallyOpen;
    private final double start;
    private final double within;
    private final boolean below;
    private int loopsPressed = 0;
    private boolean arrived = false; // near the start and on its way there when the switch closed
    private double corrected = 0.0; // by all corrections since the code started
    private boolean tooMuch = false;
    private boolean towardSwitch = false; // on its last movement
    private double lastPosition = Double.NaN;
    private int loopsApart = 0;

    /**
     * @param normallyOpen the kind of switch, wired between signal and ground
     * @param start        where the switch is, in the units of the mechanism
     * @param within       the largest error of the count that it may correct, plus the distance from
     *                     {@code start} at which the switch closes, in the same units
     * @param below        true when the mechanism moves to smaller numbers to reach the switch
     */
    public HomeSwitch(boolean normallyOpen, double start, double within, boolean below) {
        this.normallyOpen = normallyOpen;
        this.start = start;
        this.within = within;
        this.below = below;
    }

    /**
     * Call it once in every loop.
     *
     * @param input    what DigitalInput.get() says; an open circuit reads true
     * @param position where the mechanism says it is
     * @return true in the one loop in which the mechanism has just reached the switch. The caller then
     *         sets the position to {@code start}.
     */
    public boolean justReached(boolean input, double position) {
        boolean pressed = normallyOpen ? !input : input;
        if (position != lastPosition) { // otherwise no new reading came, or it stands still
            towardSwitch = below ? position < lastPosition : position > lastPosition; // false in the first loop
        }
        boolean near = Math.abs(position - start) <= within;
        loopsApart = pressed != near ? loopsApart + 1 : 0;
        lastPosition = position;
        loopsPressed = pressed ? loopsPressed + 1 : 0;
        if (loopsPressed == 1) {
            arrived = towardSwitch && near;
        }
        if (loopsPressed != LOOPS_TO_BELIEVE || !arrived) { // it can bounce a little on its hard stop
            return false;
        }
        tooMuch = Math.abs(corrected + position - start) > within;
        corrected += tooMuch ? 0.0 : position - start;
        return !tooMuch;
    }

    /** True when for a second only one of the two has said that the mechanism is at the switch: its count, or the
     *  switch. Also true when the corrections together would be too large. */
    public boolean disagrees() { return tooMuch || loopsApart >= LOOPS_TO_ARRIVE; }
}
