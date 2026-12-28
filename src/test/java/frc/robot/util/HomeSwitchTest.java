package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** A broken wire must not set the zero of a raised mechanism. */
class HomeSwitchTest {

    /** How often the switch says "just reached" on this way. It is really pressed below {@code at}. */
    private static int reached(boolean normallyOpen, double wireBreaksAt, double at, double... positions) {
        HomeSwitch home = new HomeSwitch(normallyOpen, 0.0, 1.0, true);
        int times = 0;
        boolean broken = false;
        for (double position : positions) {
            broken |= Math.abs(position - wireBreaksAt) < 0.01;
            boolean closed = normallyOpen == (position <= at);
            for (int loop = 0; loop < 3; loop++) {
                times += home.justReached(broken || !closed, position) ? 1 : 0; // an open circuit reads true
            }
        }
        return times;
    }

    @Test
    void itIsReachedOnceEachTimeItComesDown() {
        for (boolean normallyOpen : new boolean[] {false, true}) {
            assertEquals(2, reached(normallyOpen, 99, 0.3, 0.0, 5.0, 38.0, 5.0, 0.6, 0.2, 0.1, 0.1, 5.0, 0.2),
                "normally open: " + normallyOpen);
            assertEquals(0, reached(normallyOpen, 99, 0.3, 0.0, 0.0, 0.2, 5.0), "it starts there and goes up");
            assertEquals(0, reached(normallyOpen, 99, 20.0, 38.0, 21.0, 19.0, 0.5), "pressed far from the start");
        }
    }

    @Test
    void aBrokenWireIsNoHome() {
        for (boolean normallyOpen : new boolean[] {false, true}) {
            assertEquals(0, reached(normallyOpen, 38.0, 0.3, 0.0, 20.0, 38.0, 38.0, 20.0, 0.2), "raised");
            assertEquals(0, reached(normallyOpen, 20.0, 0.3, 38.0, 20.0, 5.0, 0.2), "on its way down");
            assertEquals(0, reached(normallyOpen, 0.8, 0.3, 0.0, 0.5, 0.8, 5.0), "near the start, on its way up");
        }
    }

    /** The switch answers in every loop, but a new position does not always come. */
    @Test
    void aPositionThatIsOneLoopOldIsNoStop() {
        HomeSwitch home = new HomeSwitch(false, 0.0, 1.0, true);
        home.justReached(false, 5.0);
        home.justReached(false, 0.6);
        assertEquals(false, home.justReached(true, 0.6));
        assertEquals(false, home.justReached(true, 0.6));
        assertEquals(true, home.justReached(true, 0.6), "pressed for three loops");
        assertEquals(false, home.justReached(true, 0.6), "only once");
    }

    @Test
    void aBounceOnTheHardStopStillCounts() {
        HomeSwitch home = new HomeSwitch(false, 0.0, 1.0, true);
        home.justReached(false, 5.0);
        home.justReached(true, 0.6);
        home.justReached(true, 0.2);
        assertEquals(true, home.justReached(true, 0.25));
    }

    /** A loose contact near the start, again and again. */
    @Test
    void aLooseContactCannotMoveTheZeroFar() {
        HomeSwitch home = new HomeSwitch(false, 0.0, 1.0, true);
        double moved = 0.0;
        for (int trip = 0; trip < 10; trip++) {
            home.justReached(false, 5.0);
            home.justReached(true, 0.8);
            assertEquals(false, home.justReached(true, 0.7), "a short one");
            home.justReached(false, 0.7);
            for (double position : new double[] {0.6, 0.5, 0.4}) {
                moved += home.justReached(true, position) ? position : 0.0;
            }
        }
        assertEquals(0.8, moved, 1e-9);
        assertEquals(true, home.disagrees(), "and it says so");
    }

    /** The elevator stands higher than it counts, so it stops above the switch and is never corrected. */
    @Test
    void itSaysWhenTheSwitchAndTheCountDisagree() {
        HomeSwitch home = new HomeSwitch(true, 0.0, 1.0, true);
        for (int i = 0; i < 100; i++) {
            home.justReached(true, 5.0);
        }
        assertEquals(false, home.disagrees(), "raised");
        for (int i = 0; i < 49; i++) {
            home.justReached(true, 0.2);
            assertEquals(false, home.disagrees(), "it may still be on its way");
        }
        home.justReached(true, 0.2);
        assertEquals(true, home.disagrees());
        home.justReached(false, 0.1);
        assertEquals(false, home.disagrees(), "pressed");
        // It counts too far away to be corrected, so it would push on its hard stop.
        for (int i = 0; i < 50; i++) {
            assertEquals(false, home.justReached(false, 5.0));
        }
        assertEquals(true, home.disagrees(), "pressed, and it counts 5");
    }

    @Test
    void aSwitchAtTheUpperEnd() {
        HomeSwitch home = new HomeSwitch(false, 90.0, 3.0, false);
        home.justReached(false, 80.0);
        home.justReached(true, 88.0);
        home.justReached(true, 88.5);
        assertEquals(true, home.justReached(true, 89.0));
        home.justReached(false, 89.0);
        for (int loop = 0; loop < 3; loop++) {
            assertEquals(false, home.justReached(true, 88.5), "it moves away");
        }
    }
}