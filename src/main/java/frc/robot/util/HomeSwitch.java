package frc.robot.util;

/**
 * A limit switch at the place where a mechanism rests at power-up. It says when the zero may
 * be set again (see Sensors.java, entry 2).
 *
 * <p>The switch alone is no proof: a wire that breaks looks like a pressed switch, or like one
 * that is never pressed. So the mechanism must also be on its way toward the switch, and its
 * count must already say that it is nearly there. This corrects a count that is a little off,
 * for example after a chain has jumped a tooth. It is not for finding a lost zero.
 */
public final class HomeSwitch {
    private final boolean normallyOpen;
    private final double start;
    private final double within;
    private final boolean below;
    private boolean wasPressed;
    private boolean towardSwitch = false; // on its last movement
    private double lastPosition = Double.NaN;

    /**
     * @param normallyOpen the kind of switch, wired between signal and ground
     * @param start        where the switch is, in the units of the mechanism
     * @param within       the largest error of the count that it may correct, in the same units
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
     * @return true in the one loop in which the mechanism has just reached the switch
     */
    public boolean justReached(boolean input, double position) {
        boolean pressed = normallyOpen ? !input : input;
        if (position != lastPosition) { // otherwise no new reading came, or it stands still
            towardSwitch = below ? position < lastPosition : position > lastPosition; // false in the first loop
        }
        boolean reached = pressed && !wasPressed && towardSwitch && Math.abs(position - start) <= within;
        wasPressed = pressed;
        lastPosition = position;
        return reached;
    }
}