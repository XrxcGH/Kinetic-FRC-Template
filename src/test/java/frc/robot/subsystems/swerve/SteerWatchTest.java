package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** A steer SPARK that restarts gets no power until it has been told its wheel's angle and says so. */
class SteerWatchTest {

    private static final double WHEEL = Math.toRadians(90.0);

    private final SteerWatch watch = new SteerWatch();

    /** One loop in which the wheel stands at 90 degrees, and the SPARK says this. */
    private boolean tell(boolean restarted, double motorRad) { return watch.update(restarted, true, WHEEL, motorRad); }

    @Test
    void whileItKnowsTheAngleNothingHappens() {
        for (int i = 0; i < 10; i++) {
            assertFalse(tell(false, WHEEL + 2 * Math.PI), "a full turn more is the same angle");
            assertFalse(watch.isLost());
        }
    }

    @Test
    void afterAReportItIsToldUntilItSaysTheAngle() {
        tell(false, WHEEL);
        assertTrue(tell(true, 0.0));
        assertTrue(watch.isLost());
        watch.sent(false); // the message did not get through
        assertTrue(tell(false, 0.0), "again");
        watch.sent(true);
        assertTrue(tell(false, 0.0), "it has not arrived yet");
        assertTrue(watch.isLost());
        watch.sent(true);
        assertFalse(tell(false, WHEEL));
        assertFalse(watch.isLost());
    }

    /** The report can come up to a quarter of a second late, and the wheel must not drive that long. */
    @Test
    void anAngleThatFallsToZeroIsEnough() {
        tell(false, WHEEL);
        assertTrue(tell(false, 0.02));
        assertTrue(watch.isLost());
        watch.sent(true);
        assertFalse(tell(false, WHEEL));
        assertFalse(watch.isLost());
        assertTrue(tell(true, WHEEL), "the late report asks once more, which does no harm");
        watch.sent(true);
        tell(false, WHEEL);
        assertFalse(watch.isLost());
    }

    /** At 0 the wrong angle and the right one look the same, so only the answer to our message counts. */
    @Test
    void aWheelThatStandsAtZeroIsToldToo() {
        watch.update(false, true, 0.0, 0.0);
        assertTrue(watch.update(true, true, 0.0, 0.0));
        assertTrue(watch.isLost());
        watch.sent(true);
        assertFalse(watch.update(false, true, 0.0, 0.0));
        assertFalse(watch.isLost());
    }

    @Test
    void withoutTheCancoderItStaysWithoutPower() {
        tell(false, WHEEL);
        assertFalse(watch.update(true, false, 0.0, 0.0), "there is nothing to tell");
        for (int i = 0; i < 50; i++) {
            assertFalse(watch.update(false, false, 0.0, 0.0));
            assertTrue(watch.isLost());
        }
        assertTrue(tell(false, 0.0));
    }

    /** 1000 degrees per second, and the CANcoder is 20 ms behind. */
    @Test
    void aFastTurnThroughZeroIsNoRestart() {
        double perLoop = Math.toRadians(1000.0) * 0.02;
        for (int i = -20; i <= 20; i++) {
            assertFalse(watch.update(false, true, (i - 1) * perLoop, i * perLoop), "loop " + i);
            assertEquals(false, watch.isLost());
        }
    }
}
