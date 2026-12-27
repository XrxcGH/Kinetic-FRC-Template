package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.function.ToDoubleFunction;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.FakeMechanisms.Part;
import frc.robot.Superstructure.SuperState;

/**
 * Enabling the robot moves no mechanism, in teleop and in Test mode, wherever
 * somebody left it while the robot was disabled. The test sets the positions, as if
 * by hand, and looks at where each mechanism is told to go.
 */
class HoldStillTest {

    private static FakeMechanisms robot;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        robot = new FakeMechanisms();
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
    }

    @BeforeEach
    void disabledWithEverythingStowed() {
        enable(false);
        moveByHand(p -> p.stowed);
        robot.superstructure.setScoreRelease(false);
        robot.superstructure.setState(SuperState.START);
        loops(3);
    }

    private static void enable(boolean on) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(on);
        DriverStationSim.notifyNewData();
    }

    private static void loops(int n) {
        for (int i = 0; i < n; i++) {
            robot.superstructure.periodic();
            robot.parts.forEach(p -> p.periodic.run());
        }
    }

    /** Three tenths of its own travel away, so this fits every robot. */
    private static double byHand(Part p) { return p.away(0.3); }

    /** In small steps: a jump looks like a motor controller that lost its zero. */
    private static void moveByHand(ToDoubleFunction<Part> to) {
        double[] from = robot.parts.stream().mapToDouble(p -> p.at).toArray();
        for (int i = 1; i <= 20; i++) {
            for (int n = 0; n < from.length; n++) {
                Part p = robot.parts.get(n);
                p.at = from[n] + (to.applyAsDouble(p) - from[n]) * i / 20.0;
            }
            loops(1);
        }
        loops(3);
    }

    private static void assertEveryTargetIsWhereItStands(String when) {
        for (Part p : robot.parts) {
            assertEquals(p.at, p.target.getAsDouble(), 1e-9, p.name + ", " + when);
        }
    }

    @Test
    void enablingMovesNothingThatWasMovedByHand() {
        moveByHand(HoldStillTest::byHand);
        enable(true);
        loops(50);
        assertEveryTargetIsWhereItStands("50 loops after enabling, with nothing pressed");
    }

    /** It holds against gravity, so the target must not follow a mechanism that sinks. */
    @Test
    void onceEnabledTheTargetStays() {
        moveByHand(HoldStillTest::byHand);
        enable(true);
        loops(2);
        for (Part p : robot.parts) {
            p.at -= 0.05 * p.travel();
        }
        loops(5);
        for (Part p : robot.parts) {
            assertEquals(byHand(p), p.target.getAsDouble(), 1e-9, p.name);
        }
    }

    @Test
    void theFirstStateMovesThemAsBefore() {
        moveByHand(HoldStillTest::byHand);
        enable(true);
        loops(2);
        robot.superstructure.setState(SuperState.IDLE);
        loops(1);
        for (Part p : robot.parts) {
            // IDLE leaves the climber where it is.
            assertEquals(p.stowedByIdle ? p.stowed : byHand(p), p.target.getAsDouble(), 1e-9, p.name);
        }
    }

    /** Pushed past a soft limit by hand: even the small way back would be a movement. */
    @Test
    void aMechanismBeyondItsSoftLimitStaysThereToo() {
        for (boolean above : new boolean[] {true, false}) {
            moveByHand(p -> above ? p.max + 0.03 * p.travel() : p.min - 0.03 * p.travel());
            enable(true);
            loops(10);
            assertEveryTargetIsWhereItStands(above ? "above" : "below");
            enable(false);
        }
    }

    @Test
    void aMechanismThatIsNotStowedIsNamed() {
        assertEquals(List.of(), robot.superstructure.notStowed());
        moveByHand(p -> p.away(0.05));
        assertEquals(List.of(), robot.superstructure.notStowed(), "within a tenth of the travel");
        for (Part raised : robot.parts) {
            moveByHand(p -> p == raised ? byHand(p) : p.stowed);
            // The turret cannot tip the robot, and no state stows the climber.
            boolean named = raised.stowedByIdle && !raised.name.equals("turret");
            assertEquals(named ? List.of(raised.name) : List.of(), robot.superstructure.notStowed());
        }
    }

    /** The alert advises HOLD or IDLE, so both must stow everything that it names. */
    @Test
    void holdAndIdleStowWhatTheAlertNames() {
        for (SuperState state : new SuperState[] {SuperState.HOLD, SuperState.IDLE}) {
            disabledWithEverythingStowed();
            moveByHand(HoldStillTest::byHand);
            List<String> named = robot.superstructure.notStowed();
            assertFalse(named.isEmpty());
            enable(true);
            robot.superstructure.setState(state);
            loops(2);
            for (String name : named) {
                Part p = robot.part(name);
                assertEquals(p.stowed, p.target.getAsDouble(), 1e-9, name + " in " + state);
            }
        }
    }

    /** Test mode straight after a state that left other targets behind. */
    @Test
    void testModeMovesNothing() {
        enable(true);
        robot.superstructure.setState(SuperState.SCORE_HIGH);
        loops(2);
        moveByHand(HoldStillTest::byHand);
        robot.superstructure.holdStill(); // what RobotContainer.setTestMode does
        robot.superstructure.setState(SuperState.TEST);
        loops(50);
        assertEveryTargetIsWhereItStands("50 loops in Test mode");
    }

    /** Elevator, arm, and wrist must all have arrived before the piece is let go. */
    @Test
    void thePieceIsReleasedOnlyWhenEveryMechanismHasArrived() {
        enable(true);
        List<String> names = List.of("elevator", "arm", "wrist", "none");
        double[] scoring = {ElevatorConstants.Preset.HIGH.inches(), ArmConstants.Preset.SCORE.degrees(),
            WristConstants.Preset.SCORE.degrees()};
        robot.superstructure.setState(SuperState.SCORE_HIGH);
        for (String late : names) {
            robot.superstructure.setScoreRelease(false);
            moveByHand(p -> {
                int i = names.indexOf(p.name);
                return i < 0 ? p.stowed : scoring[i] - (p.name.equals(late) ? 0.15 * p.travel() : 0.0);
            });
            double holding = robot.endEffector.getCommandedSpeed();
            robot.superstructure.setScoreRelease(true);
            loops(1);
            assertEquals(late.equals("none"), robot.endEffector.getCommandedSpeed() != holding, "not arrived: " + late);
        }
    }
}
