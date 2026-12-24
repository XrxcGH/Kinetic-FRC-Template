package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;

import frc.robot.RobotHarness.Mode;
import frc.robot.Superstructure.SuperState;

/**
 * A button pressed before teleop must not do anything in teleop. WPILib remembers
 * a press until it is read, so a tap while disabled used to raise the climber on
 * the first loop of teleop, with nobody touching the controller.
 */
class StaleButtonTest {

    private static final int A = 1, B = 2, X = 3, Y = 4, LB = 5, RB = 6, BACK = 7, START = 8;

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }
    @BeforeEach void reset() { h.reset(RobotHarness.at(5, 4, 90)); }

    private static void button(XboxControllerSim c, int button, boolean down) {
        c.setRawButton(button, down);
        c.notifyNewData();
    }

    private static void tap(XboxControllerSim c, int button) {
        button(c, button, true);
        h.run(0.1);
        button(c, button, false);
        h.run(0.1);
    }

    @Test
    void operatorButtonsTappedWhileDisabledDoNothingInTeleop() {
        for (int b : new int[] {A, B, X, Y, LB, RB, BACK}) {
            tap(h.operator, b);
        }
        h.run(1.0);
        h.setMode(Mode.TELEOP);
        h.run(0.5);
        assertEquals(SuperState.START, h.robot.superstructureState());
    }

    @Test
    void operatorButtonsTappedInAutonomousDoNothingInTeleop() {
        h.setMode(Mode.AUTO);
        h.run(0.2);
        tap(h.operator, RB);
        tap(h.operator, A);
        h.setMode(Mode.TELEOP); // straight from autonomous, with no disabled moment between
        h.run(0.5);
        assertEquals(SuperState.START, h.robot.superstructureState());
    }

    @Test
    void aBumperTappedWhileDisabledDoesNotZeroTheHeadingInTeleop() {
        tap(h.driver, LB);
        h.setMode(Mode.TELEOP);
        h.run(0.2);
        assertEquals(90.0, h.pose().getRotation().getDegrees(), 1.0);
    }

    @Test
    void aHeldButtonMustBeLetGoFirst() {
        for (int b : new int[] {A, X, Y, BACK, RB}) {
            h.reset(RobotHarness.at(5, 4, 0));
            button(h.operator, b, true);
            h.run(0.2);
            h.setMode(Mode.TELEOP);
            h.run(0.5);
            assertEquals(SuperState.START, h.robot.superstructureState(), "button " + b + " was held at enable");
        }
        button(h.operator, RB, false);
        h.run(0.1);
        button(h.operator, RB, true);
        h.run(0.1);
        assertEquals(SuperState.CLIMB_DEPLOY, h.robot.superstructureState(), "a new press works");
    }

    @Test
    void aHeldDpadMustBeLetGoFirst() {
        h.operator.setPOV(0);
        h.operator.notifyNewData();
        h.setMode(Mode.TELEOP);
        h.run(0.5);
        assertEquals(SuperState.START, h.robot.superstructureState());
        h.operator.setPOV(-1);
        h.operator.notifyNewData();
        h.run(0.1);
        h.operator.setPOV(0);
        h.operator.notifyNewData();
        h.run(0.1);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
    }

    @Test
    void holdToRunButtonsStillWorkInTeleop() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        button(h.operator, Y, true);
        h.run(0.1);
        assertEquals(SuperState.AIM, h.robot.superstructureState());
        button(h.operator, Y, false);
        h.run(0.1);
        assertEquals(SuperState.HOLD, h.robot.superstructureState());
        tap(h.operator, START);
        assertEquals(SuperState.START, h.robot.superstructureState());
    }

    /** WPILib cannot clear the presses of a controller that is unplugged when teleop starts. */
    @Test
    void aPressFromBeforeTheControllerWasUnpluggedDoesNothing() {
        tap(h.operator, RB);
        DriverStationSim.setJoystickButtonCount(1, 0);
        DriverStationSim.setJoystickAxisCount(1, 0);
        DriverStationSim.setJoystickPOVCount(1, 0);
        DriverStationSim.notifyNewData();
        h.setMode(Mode.TELEOP);
        h.run(0.2);
        DriverStationSim.setJoystickButtonCount(1, 10);
        DriverStationSim.setJoystickAxisCount(1, 6);
        DriverStationSim.setJoystickPOVCount(1, 1);
        h.releaseAll();
        h.run(0.2);
        assertEquals(SuperState.START, h.robot.superstructureState());
    }
}
