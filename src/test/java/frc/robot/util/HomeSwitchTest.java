package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** A broken wire must not set the zero of a raised mechanism. */
class HomeSwitchTest {

    /** An elevator with a hard stop at 0 and a switch that closes 0.4 in above it. It goes where its count sends it. */
    private static final class Lift {
        final boolean normallyOpen;
        final HomeSwitch home;
        double at; // where it really is
        double error; // its count says so much more
        boolean broken; // the wire
        int corrections;
        double rest; // it stops so far above its target

        Lift(boolean normallyOpen, double error) {
            this.normallyOpen = normallyOpen;
            this.error = error;
            home = new HomeSwitch(normallyOpen, 0.0, 0.4, 1.0, true);
        }

        void goTo(double target, int loops) {
            for (int i = 0; i < loops; i++) {
                double way = target + rest - (at + error);
                at = Math.max(0.0, at + Math.copySign(Math.min(0.2, Math.abs(way)), way));
                boolean pressed = at <= 0.4;
                if (home.mustCorrect(broken || normallyOpen != pressed, at + error)) { // an open circuit reads true
                    corrections++;
                    error = -at;
                }
            }
        }

        Lift trips(int trips) {
            for (int i = 0; i < trips; i++) {
                goTo(20.0, 150);
                goTo(0.0, 200);
            }
            return this;
        }

        @Override public String toString() {
            return "normally open " + normallyOpen + ", at " + at + ", error " + error + ", corrections " + corrections;
        }
    }

    /** The count is this much too high, so without a correction it would push on its hard stop for good. */
    @Test
    void aCountThatIsTooHighIsCorrectedOrReported() {
        for (boolean normallyOpen : new boolean[] {false, true}) {
            for (double error : new double[] {0.5, 0.6, 0.7, 0.8, 0.9, 1.0}) {
                Lift lift = new Lift(normallyOpen, error).trips(3);
                assertEquals(1, lift.corrections, "was " + error + ": " + lift);
                assertEquals(0.0, lift.error, 1e-9, "was " + error + ": " + lift);
                assertFalse(lift.home.disagrees(), "was " + error + ": " + lift);
            }
            for (double error : new double[] {1.1, 1.3, 3.0}) {
                Lift lift = new Lift(normallyOpen, error).trips(3);
                assertEquals(0, lift.corrections, "was " + error + ": " + lift);
                assertTrue(lift.home.disagrees(), "was " + error + ": " + lift);
            }
        }
    }

    /** It stands higher than it counts, so it stops above the switch. */
    @Test
    void aCountThatIsTooLowIsReported() {
        for (boolean normallyOpen : new boolean[] {false, true}) {
            for (double error : new double[] {-0.5, -0.8, -3.0}) {
                Lift lift = new Lift(normallyOpen, error);
                lift.at = 5.0;
                lift.trips(1);
                assertEquals(0, lift.corrections, "was " + error + ": " + lift);
                assertTrue(lift.home.disagrees(), "was " + error + ": " + lift);
            }
        }
    }

    /** The switch closes above the hard stop. That must not add up to an error, trip after trip. */
    @Test
    void aHealthyCountStaysAsItIs() {
        for (boolean normallyOpen : new boolean[] {false, true}) {
            for (double rest : new double[] {0.0, 0.05, 0.1, 0.3}) {
                Lift lift = new Lift(normallyOpen, 0.0);
                lift.rest = rest;
                for (int trip = 0; trip < 30; trip++) {
                    lift.trips(1);
                    assertEquals(0, lift.corrections, "rests at " + rest + ": " + lift);
                    assertFalse(lift.home.disagrees(), "rests at " + rest + ": " + lift);
                }
            }
        }
    }

    @Test
    void aBrokenWireIsNoHome() {
        for (boolean normallyOpen : new boolean[] {false, true}) {
            for (double height : new double[] {0.6, 5.0, 20.0}) {
                Lift lift = new Lift(normallyOpen, 0.0);
                lift.goTo(height, 150);
                lift.broken = true;
                lift.goTo(height + 3.0, 100);
                assertEquals(0, lift.corrections, "on its way up from " + height + ": " + lift);
                lift.trips(2);
                assertEquals(0, lift.corrections, "broken at " + height + ": " + lift);
            }
            Lift lift = new Lift(normallyOpen, 0.0);
            lift.goTo(20.0, 150);
            lift.goTo(0.0, 50);
            lift.broken = true; // on its way down
            lift.goTo(0.0, 200);
            assertEquals(0, lift.corrections, lift.toString());
            lift.goTo(20.0, 150);
            assertTrue(!normallyOpen == lift.home.disagrees(), "raised, and it looks pressed: " + lift);
            lift.goTo(0.0, 200);
            assertTrue(lift.home.disagrees(), "down again: " + lift);
        }
    }

    /** A loose contact near the start, again and again. */
    @Test
    void aLooseContactCannotMoveTheZeroFar() {
        for (int side : new int[] {1, -1}) { // a switch at the lower end, and one at the upper end
            HomeSwitch home = new HomeSwitch(false, 0.0, 0.4, 1.0, side > 0);
            double moved = 0.0;
            for (int trip = 0; trip < 10; trip++) {
                for (int i = 0; i < 20; i++) {
                    home.mustCorrect(false, side * 5.0);
                }
                for (int i = 0; i < 24; i++) {
                    assertFalse(home.mustCorrect(true, side * 0.7), "a short one");
                }
                for (int i = 0; i < 20; i++) {
                    home.mustCorrect(false, side * 0.6);
                }
                for (int i = 0; i < 40; i++) {
                    moved += home.mustCorrect(true, side * 0.45) ? 0.45 : 0.0;
                }
            }
            assertEquals(0.9, moved, 1e-9, "side " + side);
            assertTrue(home.disagrees(), "and it says so");
        }
    }

    /** It jumps off its hard stop, and the contact chatters. It is still the same arrival. */
    @Test
    void aBounceOnTheHardStopStillCounts() {
        HomeSwitch home = new HomeSwitch(false, 0.0, 0.4, 1.0, true);
        int corrections = 0;
        double[] bounce = {5.0, 1.2, 0.8, 1.0, 1.3, 1.4, 1.3, 1.1, 0.8, 0.9, 0.95, 0.8};
        for (int i = 0; i < 60; i++) {
            double position = bounce[Math.min(i, bounce.length - 1)];
            boolean pressed = position <= 1.2 && i != 3 && i != 9;
            corrections += home.mustCorrect(pressed, position) ? 1 : 0;
        }
        assertEquals(1, corrections);
    }

    @Test
    void itStartsOnTheSwitch() {
        HomeSwitch home = new HomeSwitch(false, 0.0, 0.4, 1.0, true);
        for (int i = 0; i < 100; i++) {
            assertFalse(home.mustCorrect(true, 0.7), "nobody saw how it came there");
        }
        assertTrue(home.disagrees());
    }

    @Test
    void aSwitchAtTheUpperEnd() {
        HomeSwitch home = new HomeSwitch(false, 90.0, 1.0, 5.0, false);
        home.mustCorrect(false, 80.0);
        int corrections = 0;
        for (int i = 0; i < 50; i++) {
            corrections += home.mustCorrect(true, Math.min(87.0, 85.0 + i)) ? 1 : 0;
        }
        assertEquals(1, corrections);
        for (int i = 0; i < 20; i++) {
            home.mustCorrect(false, 87.0);
        }
        for (int i = 0; i < 50; i++) {
            assertFalse(home.mustCorrect(true, 86.0), "it moves away");
        }
    }
}
