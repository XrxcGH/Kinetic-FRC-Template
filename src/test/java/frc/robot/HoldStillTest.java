package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.ToDoubleFunction;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.FakeMechanisms.Part;
import frc.robot.Superstructure.SuperState;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;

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
        robot.superstructure.setManualInputs(0.0, 0.0);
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

    /** While enabled: disabling would stop them anyway. */
    @Test
    void holdStillStopsWhatSpins() {
        enable(true);
        double[] roller = {Double.NaN};
        Intake intake = new Intake(new IntakeIO() {
            @Override public void updateInputs(IntakeIOInputs in) { in.pivotConnected = in.rollerConnected = true; }
            @Override public void setRoller(double output) { roller[0] = output; }
        });
        intake.setRollerSpeed(0.5);
        intake.periodic();
        assertEquals(0.5, roller[0], 1e-9);
        intake.holdStill();
        intake.periodic();
        assertEquals(0.0, roller[0], 1e-9);

        robot.shooter.setSpeed(30.0);
        robot.shooter.holdStill();
        assertEquals(0.0, robot.shooter.getTargetTopRps(), 1e-9);
        robot.indexer.setSpeed(0.5);
        robot.indexer.holdStill();
        assertEquals(0.0, robot.indexer.getCommandedSpeed(), 1e-9);
        robot.endEffector.setSpeed(0.5);
        robot.endEffector.holdStill();
        assertEquals(0.0, robot.endEffector.getCommandedSpeed(), 1e-9);
    }

    /** Test mode straight after a state that left other targets behind. */
    @Test
    void testModeMovesNothing() {
        enable(true);
        robot.superstructure.setState(SuperState.SCORE_HIGH);
        loops(2);
        moveByHand(HoldStillTest::byHand);
        robot.superstructure.setState(SuperState.TEST); // what RobotContainer.setTestMode does
        loops(50);
        assertEveryTargetIsWhereItStands("50 loops in Test mode");
    }

    /** As after a restart of the code in a match: enabled in the first, second, or third loop, and nobody pressed anything. */
    @Test
    void enabledRightAfterTheCodeStartsEachHoldsWhereItIs() {
        for (SuperState state : new SuperState[] {SuperState.START, SuperState.TEST}) {
            for (int disabledLoops = 0; disabledLoops < 3; disabledLoops++) {
                FakeMechanisms fresh = new FakeMechanisms();
                // Never at 0: that is also what an input says before it was read.
                fresh.parts.forEach(p -> p.at = p.away(Math.abs(byHand(p)) > 0.05 * p.travel() ? 0.3 : 0.5));
                for (int loop = 0; loop < 10; loop++) {
                    enable(loop >= disabledLoops);
                    if (loop == disabledLoops) {
                        fresh.superstructure.setState(state);
                    }
                    fresh.superstructure.periodic();
                    for (Part p : fresh.parts) {
                        p.periodic.run();
                        String when = p.name + ", " + state + " after " + disabledLoops + " disabled loops, in loop " + loop;
                        if (p.told.equals("position")) {
                            assertEquals(p.at, p.target.getAsDouble(), 1e-9, when);
                        }
                        if (loop > disabledLoops) {
                            assertEquals("position", p.told, "it is held, " + when);
                        }
                    }
                }
            }
        }
    }

    /** A stick that is held while the code restarts, or an early auto action: START is never applied then. */
    @Test
    void aStateBeforeTheFirstHoldLeavesNothingWithoutPower() {
        for (SuperState state : new SuperState[] {SuperState.MANUAL, SuperState.EJECT}) {
            for (int disabledLoops = 0; disabledLoops < 3; disabledLoops++) {
                FakeMechanisms fresh = new FakeMechanisms();
                fresh.parts.forEach(p -> p.at = p.away(Math.abs(byHand(p)) > 0.05 * p.travel() ? 0.3 : 0.5));
                for (int loop = 0; loop < 10; loop++) {
                    enable(loop >= disabledLoops);
                    if (loop == disabledLoops) {
                        fresh.superstructure.setState(state);
                    }
                    fresh.superstructure.periodic();
                    for (Part p : fresh.parts) {
                        p.periodic.run();
                        if (loop > disabledLoops) {
                            String when = p.name + ", " + state + " after " + disabledLoops + " disabled loops, in loop " + loop;
                            assertEquals("position", p.told, when);
                            if (HELD.contains(p.name)) {
                                assertEquals(p.at, p.target.getAsDouble(), 1e-9, when);
                            }
                        }
                    }
                }
            }
        }
    }

    /** What MANUAL and EJECT leave where it is. They give the others a place of their own. */
    private static final List<String> HELD = List.of("elevator", "arm", "wrist", "climber");

    /** One stick stops the whole move to the scoring pose, and not only its own mechanism. */
    @Test
    void takingOverWithOneStickStopsTheOthersToo() {
        for (boolean elevatorStick : new boolean[] {true, false}) {
            disabledWithEverythingStowed();
            enable(true);
            robot.superstructure.setState(SuperState.SCORE_HIGH);
            loops(2);
            moveByHand(HoldStillTest::byHand); // on the way
            robot.superstructure.setManualInputs(elevatorStick ? 0.3 : 0.0, elevatorStick ? 0.0 : 0.3);
            robot.superstructure.setState(SuperState.MANUAL);
            loops(3);
            for (Part p : robot.parts) {
                if (List.of("wrist", elevatorStick ? "arm" : "elevator").contains(p.name)) {
                    assertEquals("position", p.told, p.name);
                    assertEquals(p.at, p.target.getAsDouble(), 1e-9, p.name);
                }
            }
        }
    }

    /** Everything that goes to a place of its own for scoring must have arrived before the piece is let go. */
    @Test
    void thePieceIsReleasedOnlyWhenEveryMechanismHasArrived() {
        enable(true);
        robot.superstructure.setState(SuperState.SCORE_HIGH);
        loops(2);
        Map<String, Double> scoring = new LinkedHashMap<>();
        for (Part p : robot.parts) {
            if (Math.abs(p.target.getAsDouble() - p.stowed) > 1e-9) {
                scoring.put(p.name, p.target.getAsDouble());
            }
        }
        assertTrue(scoring.size() >= 2, "this is a test of several: " + scoring);
        List<String> names = new ArrayList<>(scoring.keySet());
        names.add("none");
        for (String late : names) {
            robot.superstructure.setScoreRelease(false);
            moveByHand(p -> scoring.containsKey(p.name)
                ? scoring.get(p.name) - (p.name.equals(late) ? 0.15 * p.travel() : 0.0) : p.stowed);
            double holding = robot.endEffector.getCommandedSpeed();
            robot.superstructure.setScoreRelease(true);
            loops(1);
            assertEquals(late.equals("none"), robot.endEffector.getCommandedSpeed() != holding, "not arrived: " + late);
            for (String name : late.equals("none") ? scoring.keySet() : List.<String>of()) { // its last numbers still look right
                robot.part(name).silent = true;
                loops(2); // the first one still reads the numbers from before
                assertEquals(holding, robot.endEffector.getCommandedSpeed(), "does not answer: " + name);
                robot.part(name).silent = false;
                loops(2);
                assertTrue(robot.endEffector.getCommandedSpeed() != holding, "answers again: " + name);
            }
        }
    }
}
