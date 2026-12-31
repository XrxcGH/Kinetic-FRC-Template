package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.wpilibj.simulation.XboxControllerSim;

import frc.robot.Constants.SwerveConstants;
import frc.robot.RobotHarness.Mode;

/**
 * SysId drives the robot by itself, so it runs only while its buttons are held.
 * One tap used to send the robot 35 m across the room.
 */
class SysIdHoldTest {

    private static final int X = 3, Y = 4, BACK = 7, START = 8;

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }
    @BeforeEach void reset() { h.reset(RobotHarness.at(5, 4, 0)); }

    private static void hold(XboxControllerSim c, int modifier, int direction, boolean down) {
        c.setRawButton(modifier, down);
        c.setRawButton(direction, down);
        c.notifyNewData();
    }

    private static double driven() { return h.pose().getX() - 5.0; }

    private static void enterTest() {
        h.setMode(Mode.TEST);
        h.run(0.1);
    }

    @Test
    void lettingGoStopsTheDriveTest() {
        for (int modifier : new int[] {BACK, START}) {
            h.reset(RobotHarness.at(5, 4, 0));
            enterTest();
            hold(h.driver, modifier, Y, true);
            h.run(1.0);
            assertTrue(driven() > 0.02, "the test must drive while it is held: " + driven());
            hold(h.driver, modifier, Y, false);
            h.run(1.0);
            assertEquals(0.0, h.speed(), 0.1, "stopped 1 s after letting go"); // a NEO with a high gear needs the longest
            double x = driven();
            h.run(5.0);
            assertEquals(x, driven(), 0.05, "and it stays stopped");
        }
    }

    /** From +4 V straight to -4 V would be hard on the gearboxes and on whoever stands there. */
    @Test
    void anotherDirectionNeedsARelease() {
        enterTest();
        hold(h.driver, BACK, Y, true);
        h.run(0.5);
        h.driver.setRawButton(Y, false);
        h.driver.setRawButton(X, true); // in the same loop
        h.driver.notifyNewData();
        h.run(1.0);
        assertEquals(0.0, h.speed(), 0.05, "stopped, and not in reverse");
        hold(h.driver, BACK, X, false);
        h.run(0.1);
        hold(h.driver, BACK, X, true);
        h.run(0.5);
        assertTrue(h.speed() > 0.05, "after letting go it runs");
    }

    @Test
    void lettingGoOfOneOfTheTwoButtonsIsEnough() {
        enterTest();
        hold(h.driver, BACK, X, true);
        h.run(0.5);
        assertTrue(driven() < -0.02, "reverse: " + driven());
        h.driver.setRawButton(BACK, false);
        h.driver.notifyNewData();
        h.run(1.0);
        assertEquals(0.0, h.speed(), 0.05);
    }

    @Test
    void holdingForeverEndsAtTheLimitAndDoesNotStartAgain() {
        for (int modifier : new int[] {BACK, START}) {
            h.reset(RobotHarness.at(5, 4, 0));
            enterTest();
            hold(h.driver, modifier, Y, true);
            h.run(15.0);
            assertEquals(0.0, h.speed(), 0.05);
            assertTrue(driven() < SwerveConstants.SYSID_MAX_DISTANCE_METERS + 1.5, "drove " + driven() + " m");
        }
    }

    @Test
    void disablingOrLeavingTestEndsIt() {
        for (Mode next : new Mode[] {Mode.DISABLED, Mode.TELEOP, Mode.AUTO}) {
            h.reset(RobotHarness.at(5, 4, 0));
            enterTest();
            hold(h.driver, BACK, Y, true);
            h.run(0.5);
            h.setMode(next);
            h.run(1.0);
            assertEquals(0.0, h.speed(), 0.05, next.name());
            h.setMode(Mode.TEST); // the buttons are still down
            h.run(0.5);
            assertEquals(0.0, h.speed(), 0.05, "a held button must be let go first, after " + next);
        }
    }

    @Test
    void theElevatorTestIsHoldToRunToo() {
        for (int modifier : new int[] {BACK, START}) {
            h.reset(RobotHarness.at(5, 4, 0));
            enterTest();
            hold(h.operator, modifier, Y, true);
            h.run(0.2);
            assertTrue(h.robot.elevatorTestRuns(), "it runs while it is held");
            hold(h.operator, modifier, Y, false);
            h.run(0.04);
            assertFalse(h.robot.elevatorTestRuns(), "letting go ends it");

            hold(h.operator, modifier, Y, true);
            h.run(0.2);
            h.setMode(Mode.DISABLED);
            assertFalse(h.robot.elevatorTestRuns(), "disabling ends it");
        }
    }
}
