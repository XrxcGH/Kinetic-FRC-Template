package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.function.BooleanSupplier;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.revrobotics.REVLibError;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.RobotHarness.Mode;
import frc.robot.Superstructure.SuperState;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.util.SparkUtil;
import frc.robot.util.ZeroWatch;

/** What goes wrong inside the robot has to reach the drive team: the alerts and Driver/Ready, on the whole robot. */
class DashboardAlertsTest {

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }

    @BeforeEach
    void reset() {
        for (XboxControllerSim c : new XboxControllerSim[] {h.driver, h.operator}) {
            c.setAxisCount(6);
            c.setButtonCount(10);
        }
        h.reset(RobotHarness.at(5, 4, 0));
        stow();
    }

    private static void stow() {
        h.setMode(Mode.TELEOP);
        superstructure().setState(SuperState.IDLE);
        runUntil(() -> superstructure().notStowed().isEmpty(), "everything is stowed");
        h.setMode(Mode.DISABLED);
        h.run(0.1);
    }

    /** At the speed of a real clock, because the simulated TalonFX motors have a clock of their own. */
    private static void runUntil(BooleanSupplier done, String what) {
        for (int i = 0; i < 500 && !done.getAsBoolean(); i++) {
            h.run(Constants.LOOP_PERIOD_SECS);
            try {
                Thread.sleep(20);
            } catch (InterruptedException ex) {
                throw new IllegalStateException(ex);
            }
        }
        assertTrue(done.getAsBoolean(), "10 seconds were not enough until " + what);
    }

    /** A private field, because a robot has no way to break itself on purpose. */
    @SuppressWarnings("unchecked")
    private static <T> T field(Object owner, String name) {
        try {
            var f = owner.getClass().getDeclaredField(name);
            f.setAccessible(true);
            return (T) f.get(owner);
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
    }

    private static Superstructure superstructure() { return field(h.robot, "superstructure"); }

    private static boolean ready() { return SmartDashboard.getBoolean("Driver/Ready", false); }

    /** Every alert that is up now. */
    private static String alerts() {
        SmartDashboard.updateValues();
        StringBuilder all = new StringBuilder();
        for (String level : new String[] {"errors", "warnings"}) {
            for (String text : NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Alerts/" + level)
                    .getStringArray(new String[0])) {
                all.append(text).append('\n');
            }
        }
        return all.toString();
    }

    @Test
    void readyGoesOffWhenAMechanismIsSwitchedOff() {
        assertTrue(ready(), "nothing is wrong: " + alerts());

        // The elevator's sides were apart for a moment and agree again. It stays off until it is disabled.
        Elevator elevator = field(h.robot, "elevator");
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        try {
            var stopped = Elevator.class.getDeclaredField("sidesStopped");
            stopped.setAccessible(true);
            stopped.setBoolean(elevator, true);
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
        h.run(0.1);
        assertFalse(ready(), "the elevator does not work");
        assertTrue(alerts().contains("The elevator is switched off, because its two sides"), alerts());
        h.setMode(Mode.DISABLED);
        h.run(0.1);
        assertTrue(ready(), alerts());

        for (String name : new String[] {"elevator", "arm", "wrist", "turret", "intake"}) {
            ZeroWatch zero = field(field(h.robot, name), "zero");
            zero.update(true, false, true, 0.0, 1.0); // as after a start without an answer
            h.run(0.04);
            assertFalse(ready(), name + " does not know where it is");
            assertTrue(alerts().contains("The " + name + " is switched off"), alerts());
            zero.zeroed();
            h.run(0.04);
            assertTrue(ready(), name + ": " + alerts());
        }

        // Last, because this one stays until the code restarts.
        SparkUtil.tryUntilOk(1, "Test motor 99", () -> REVLibError.kError);
        h.run(0.04);
        assertFalse(ready(), "a motor runs without its limits");
        assertTrue(alerts().contains("Test motor 99 did not take its settings"), alerts());
    }

    @Test
    void aRaisedElevatorIsNamedWhileDisabled() {
        assertFalse(alerts().contains("Not stowed"), alerts());
        h.setMode(Mode.TELEOP);
        superstructure().setState(SuperState.SCORE_HIGH);
        Elevator elevator = field(h.robot, "elevator");
        runUntil(() -> elevator.getPositionInches() > Constants.ElevatorConstants.Preset.HIGH.inches() / 2.0, "it is up");
        assertFalse(alerts().contains("Not stowed"), "only while there is time to do something");
        h.setMode(Mode.DISABLED);
        h.run(0.04);
        assertTrue(alerts().contains("Not stowed: elevator"), alerts());
        stow();
        assertFalse(alerts().contains("Not stowed"), "the advice in the alert works: " + alerts());
    }

    /** Straight from a movement into Test mode, with no disabled moment between. */
    @Test
    void enteringTestModeStopsAMovement() {
        Elevator elevator = field(h.robot, "elevator");
        h.setMode(Mode.TELEOP);
        superstructure().setState(SuperState.SCORE_HIGH);
        h.run(0.3);
        h.setMode(Mode.TEST);
        h.run(1.0);
        assertTrue(elevator.getTargetInches() < 0.8 * Constants.ElevatorConstants.Preset.HIGH.inches(),
            "it must hold where it was, and not go on to " + elevator.getTargetInches());
    }

    @Test
    void aSilentModuleAndCameraAreNamed() {
        h.camera.connected = false;
        h.run(0.04);
        assertTrue(alerts().contains("Camera(s) not connected: "), alerts());
        h.camera.connected = true;
        h.run(0.04);
        assertFalse(alerts().contains("not connected: "), alerts());
        assertEquals(List.of(), h.robot.swerve.silentModules());
    }
}
