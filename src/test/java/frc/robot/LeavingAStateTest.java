package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.wpilibj.simulation.XboxControllerSim;

import frc.robot.RobotHarness.Mode;
import frc.robot.Superstructure.SuperState;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;

/** What a state started stops when the operator leaves it, and an eject moves no arm. */
class LeavingAStateTest {

    private static final int A = 1, RB = 6, BACK = 7, START = 8;

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }

    @BeforeEach
    void reset() {
        h.reset(RobotHarness.at(5, 4, 0));
        h.setMode(Mode.TELEOP);
        run(0.2);
    }

    /** At the speed of a real clock, because the simulated TalonFX motors have a clock of their own. */
    private static void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / Constants.LOOP_PERIOD_SECS); i++) {
            h.run(Constants.LOOP_PERIOD_SECS);
            try {
                Thread.sleep(20);
            } catch (InterruptedException ex) {
                throw new IllegalStateException(ex);
            }
        }
    }

    private static void button(XboxControllerSim c, int button, boolean down) {
        c.setRawButton(button, down);
        c.notifyNewData();
    }

    private static void tap(int button) {
        button(h.operator, button, true);
        run(0.1);
        button(h.operator, button, false);
    }

    private static <T extends Mechanism> T find(Class<T> type) {
        return h.robot.mechanismsForTest().stream().filter(type::isInstance).map(type::cast).findFirst().orElseThrow();
    }

    private static double rollerSpeed() {
        try {
            var speed = Intake.class.getDeclaredField("rollerSpeed");
            speed.setAccessible(true);
            return speed.getDouble(find(Intake.class));
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
    }

    @Test
    void startStopsTheIntakeRoller() {
        tap(A);
        run(0.3);
        assertTrue(rollerSpeed() > 0.0, "the roller runs first");
        tap(START);
        run(0.2);
        assertEquals(SuperState.IDLE, h.robot.superstructureState());
        assertEquals(0.0, rollerSpeed());
    }

    @Test
    void startStopsTheClimberOnItsWay() {
        Climber climber = find(Climber.class);
        double from = climber.getPositionRotations();
        tap(RB);
        run(0.3);
        assertEquals(SuperState.CLIMB_DEPLOY, h.robot.superstructureState());
        assertTrue(climber.getPositionRotations() > from + 0.05, "the climber moves first");
        tap(START);
        assertEquals(SuperState.IDLE, h.robot.superstructureState());
        double at = climber.getPositionRotations();
        run(2.0);
        assertEquals(at, climber.getPositionRotations(), 0.5, "it stays where Start found it. Its target is " + climber.getTargetRotations());
    }

    @Test
    void anEjectLeavesTheRaisedElevatorAlone() {
        Elevator elevator = find(Elevator.class);
        h.operator.setPOV(0); // score high
        h.operator.notifyNewData();
        double before;
        int seconds = 0;
        do { // all the way up, and still: a high gear ratio needs longer
            before = elevator.getPositionInches();
            run(1.0);
        } while (++seconds < 5 || seconds < 25 && Math.abs(elevator.getPositionInches() - before) > 0.2);
        h.operator.setPOV(-1);
        h.operator.notifyNewData();
        double at = elevator.getPositionInches();
        // Clearly raised is enough: a NEO with gains that are not tuned yet climbs slowly.
        assertTrue(at > 0.25 * Constants.ElevatorConstants.Preset.HIGH.inches(), "the elevator is up: " + at);
        button(h.operator, BACK, true);
        run(1.0);
        assertEquals(SuperState.EJECT, h.robot.superstructureState());
        assertEquals(at, elevator.getPositionInches(), 2.0, "it stays up while the piece leaves");
        assertEquals(at, elevator.getTargetInches(), 2.0, "and it is told to stay, however slowly it would sink");
    }
}
