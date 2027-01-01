package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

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
        for (int b : new int[] {A, X, Y, BACK, RB, B}) {
            h.reset(RobotHarness.at(5, 4, 0));
            button(h.operator, b, true);
            h.run(0.2);
            h.setMode(Mode.TELEOP);
            h.run(0.5);
            assertEquals(SuperState.START, h.robot.superstructureState(), "button " + b + " was held at enable");
        }
        button(h.operator, B, false);
        h.run(0.1);
        button(h.operator, B, true);
        h.run(0.1);
        assertEquals(SuperState.HOLD, h.robot.superstructureState(), "a new press works");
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
        assertEquals(SuperState.IDLE, h.robot.superstructureState());
    }

    /** The Superstructure that the robot uses, and whether X is asking it to let go of the piece. */
    private static boolean releases() {
        try {
            var superstructure = RobotContainer.class.getDeclaredField("superstructure");
            superstructure.setAccessible(true);
            var release = Superstructure.class.getDeclaredField("scoreRelease");
            release.setAccessible(true);
            return release.getBoolean(superstructure.get(h.robot));
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
    }

    private static void dpad(int angle) {
        h.operator.setPOV(angle);
        h.operator.notifyNewData();
        h.run(0.1);
    }

    /** Scoring, with X held to release the piece. */
    private static void scoreAndHoldX() {
        dpad(0);
        dpad(-1);
        button(h.operator, X, true);
        h.run(0.1);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
        assertTrue(releases());
    }

    /** X releases a piece in a SCORE_* state and shoots in the others. */
    @Test
    void xThatIsStillHeldAfterAReleaseDoesNotShoot() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        int[] buttons = {B, A, START, LB};
        SuperState[] states = {SuperState.HOLD, SuperState.INTAKE, SuperState.IDLE, SuperState.CLIMB};
        for (int i = 0; i < buttons.length; i++) {
            scoreAndHoldX();
            tap(h.operator, buttons[i]);
            assertEquals(states[i], h.robot.superstructureState(), "X is still held");
            assertFalse(releases());
            button(h.operator, X, false);
            h.run(0.1);
            assertEquals(states[i], h.robot.superstructureState(), "X was let go");
            button(h.operator, X, true);
            h.run(0.1);
            assertEquals(SuperState.SHOOT, h.robot.superstructureState(), "a new press");
            button(h.operator, X, false);
            h.run(0.1);
        }
    }

    @Test
    void xThatBeganAsShootReleasesNothing() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        button(h.operator, X, true);
        h.run(0.1);
        assertEquals(SuperState.SHOOT, h.robot.superstructureState());
        dpad(0);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
        assertFalse(releases(), "nobody pressed X for that");
        dpad(-1);
        assertFalse(releases());
        button(h.operator, X, false);
        h.run(0.1);
        scoreAndHoldX();
    }

    /** Nobody lets go of the D-pad first when a scoring move has to stop. */
    @Test
    void aButtonEndsAScoringMoveWhileTheDpadIsHeld() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        int[] buttons = {B, A, START, LB, RB};
        SuperState[] states = {SuperState.HOLD, SuperState.INTAKE, SuperState.IDLE, SuperState.CLIMB, SuperState.CLIMB_DEPLOY};
        for (int i = 0; i < buttons.length; i++) {
            dpad(0);
            assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
            tap(h.operator, buttons[i]);
            assertEquals(states[i], h.robot.superstructureState(), "the D-pad is still held");
            dpad(45);
            dpad(0);
            assertEquals(states[i], h.robot.superstructureState(), "a thumb that slips is no new press");
            dpad(270);
            assertEquals(SuperState.SCORE_MID, h.robot.superstructureState(), "another direction is");
            tap(h.operator, B);
            dpad(-1);
            assertEquals(SuperState.HOLD, h.robot.superstructureState());
        }
        dpad(0);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState(), "and so is a new press");
        dpad(-1);
    }

    @Test
    void aStickEndsAScoringMoveWhileTheDpadIsHeld() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        for (java.util.function.DoubleConsumer stick : List.<java.util.function.DoubleConsumer>of(
                StaleButtonTest::stick, StaleButtonTest::rightStick)) {
            dpad(0);
            assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
            for (int i = 0; i < 5; i++) {
                stick.accept(Constants.OperatorConstants.TRANSLATION_DEADBAND + 0.01);
            }
            stick.accept(0.0);
            h.run(0.3);
            assertEquals(SuperState.MANUAL, h.robot.superstructureState(), "the D-pad is still held");
            dpad(-1);
        }
    }

    @Test
    void aHeldDpadCountsBeforeAHeldYAndYWorksAgainAfterACall() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        button(h.operator, Y, true);
        h.run(0.1);
        dpad(0);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
        h.run(0.2);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState(), "Y is still held too");
        dpad(-1);
        assertEquals(SuperState.AIM, h.robot.superstructureState(), "only Y is held now");
        button(h.operator, Y, false);
        h.run(0.1);
        dpad(0);
        tap(h.operator, B);
        button(h.operator, Y, true);
        h.run(0.1);
        assertEquals(SuperState.AIM, h.robot.superstructureState(), "B ended the D-pad, so Y aims");
        button(h.operator, Y, false);
        dpad(-1);
    }

    private static void stick(double up) {
        h.operator.setRawAxis(1, -up); // the left stick, which a gamepad reads as -1 when pushed up
        h.operator.notifyNewData();
        h.run(Constants.LOOP_PERIOD_SECS);
    }

    private static void x(boolean down) {
        button(h.operator, X, down);
        h.run(0.1);
    }

    @Test
    void theNewestChoiceEndsAnXThatShoots() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        x(true);
        assertEquals(SuperState.SHOOT, h.robot.superstructureState());
        dpad(0);
        dpad(-1);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState(), "the D-pad tap stays, with X still held");
        assertFalse(releases());
        x(false);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
        x(true);
        assertTrue(releases(), "a new press releases");
        x(false);

        int[] buttons = {B, A, START, LB};
        SuperState[] states = {SuperState.HOLD, SuperState.INTAKE, SuperState.IDLE, SuperState.CLIMB};
        for (int i = 0; i < buttons.length; i++) {
            tap(h.operator, B);
            x(true);
            tap(h.operator, buttons[i]);
            assertEquals(states[i], h.robot.superstructureState(), "X is still held");
            x(false);
        }
    }

    @Test
    void aDpadAndAnXInTheSameLoopRelease() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        tap(h.operator, B);
        h.operator.setPOV(0);
        x(true);
        dpad(-1);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState());
        assertTrue(releases());
    }

    private static void rightStick(double up) {
        h.operator.setRawAxis(5, -up); // the right stick, up and down
        h.operator.notifyNewData();
        h.run(Constants.LOOP_PERIOD_SECS);
    }

    @Test
    void aTouchedStickDoesNotTurnXIntoAShot() {
        touchedStickDoesNotTurnXIntoAShot(StaleButtonTest::stick);
    }

    @Test
    void aTouchedRightStickDoesNotTurnXIntoAShot() {
        touchedStickDoesNotTurnXIntoAShot(StaleButtonTest::rightStick);
    }

    private static void touchedStickDoesNotTurnXIntoAShot(java.util.function.DoubleConsumer stick) {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        dpad(0);
        dpad(-1);
        double touched = Constants.OperatorConstants.TRANSLATION_DEADBAND + 0.01;
        stick.accept(touched);
        stick.accept(0.0);
        x(true);
        assertEquals(SuperState.MANUAL, h.robot.superstructureState(), "X does nothing in MANUAL");
        assertFalse(releases());
        dpad(0);
        dpad(-1);
        assertEquals(SuperState.SCORE_HIGH, h.robot.superstructureState(), "and that press stays spent");
        assertFalse(releases());
        x(false);
        x(true);
        assertTrue(releases());
        x(false);

        tap(h.operator, B);
        x(true);
        stick.accept(touched);
        stick.accept(0.0);
        h.run(0.1);
        assertEquals(SuperState.MANUAL, h.robot.superstructureState(), "a stick touched while X shoots ends the shot");
    }

    @Test
    void anXHeldWhileTheControllerDropsOutIsNotANewPress() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        scoreAndHoldX();
        tap(h.operator, B);
        DriverStationSim.setJoystickButtonCount(1, 0);
        DriverStationSim.setJoystickAxisCount(1, 0);
        DriverStationSim.setJoystickPOVCount(1, 0);
        DriverStationSim.notifyNewData();
        h.run(Constants.LOOP_PERIOD_SECS);
        DriverStationSim.setJoystickButtonCount(1, 10);
        DriverStationSim.setJoystickAxisCount(1, 6);
        DriverStationSim.setJoystickPOVCount(1, 1);
        DriverStationSim.notifyNewData();
        h.run(0.2);
        assertEquals(SuperState.HOLD, h.robot.superstructureState(), "X was never let go");
    }

    /** Or a later autonomous with a SCORE_* state lets go of the piece, although nobody touches a button. */
    @Test
    void aReleaseIsForgottenWhenTheModeChanges() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        scoreAndHoldX();
        h.robot.setDisabled();
        assertFalse(releases(), "disabled");
        h.setMode(Mode.DISABLED);
        h.releaseAll();
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        scoreAndHoldX();
        h.robot.forgetButtonPresses();
        assertFalse(releases(), "another mode");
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
