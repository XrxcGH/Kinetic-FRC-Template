package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Proxy;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.revrobotics.REVLibError;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.Constants.ClimberConstants;
import frc.robot.RobotHarness.Mode;
import frc.robot.Superstructure.SuperState;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.swerve.Module;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.util.ConfigProblems;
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
        runUntil(() -> superstructure().notStowed().isEmpty(), "everything is stowed. A kG that does not fit the "
            + "simulation holds a mechanism beside its target, on the computer only. The elevator needs a fitting SIM mass, "
            + "the arm and the wrist also SIM_SIMULATE_GRAVITY true. The simulated intake has no gravity, so a large "
            + "PIVOT_kG does not fit there");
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
            var f = (owner instanceof Class<?> c ? c : owner.getClass()).getDeclaredField(name);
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
        assertTrue(alerts().contains("disable and enable the robot"), alerts());
        assertTrue(alerts().contains("If it stops again, disable, hold the carriage, and lower it."), alerts());
        try {
            var forgot = Elevator.class.getDeclaredField("followerForgot");
            forgot.setAccessible(true);
            forgot.setBoolean(elevator, true);
            var agree = Elevator.class.getDeclaredField("agreeDebouncer"); // both sides agree here, so it would forget that again
            agree.setAccessible(true);
            agree.set(elevator, new Debouncer(60.0));
            h.run(0.1);
            assertTrue(alerts().contains("Disable, hold the carriage, and lower it. Then turn the whole robot off and on"), alerts());
            assertFalse(alerts().contains("disable and enable the robot"), alerts());
            forgot.setBoolean(elevator, false);
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
        h.setMode(Mode.DISABLED);
        h.run(0.1);
        assertTrue(ready(), alerts());

        for (Mechanism mechanism : h.robot.mechanismsForTest()) {
            if (List.of(mechanism.getClass().getDeclaredFields()).stream().noneMatch(f -> f.getName().equals("zero"))) {
                continue; // it only spins
            }
            String name = mechanism.getName().toLowerCase(Locale.ROOT);
            ZeroWatch zero = field(mechanism, "zero");
            zero.update(true, false, true, 0.0, 0.0, 1.0, 0.0); // as after a start without an answer
            h.run(0.04);
            assertFalse(ready(), name + " does not know where it is");
            assertTrue(alerts().contains("The " + name + " is switched off"), alerts());
            zero.zeroed();
            h.run(0.04);
            assertTrue(ready(), name + ": " + alerts());
        }

        SparkUtil.tryUntilOk(1, "Test motor 99", () -> REVLibError.kError);
        h.run(0.04);
        assertFalse(ready(), "a motor runs without its limits");
        assertTrue(alerts().contains("Test motor 99 did not take its settings"), alerts());
        assertFalse(alerts().contains("restart the robot code"), "new code keeps a mechanism switched off: " + alerts());
        // On a robot this one stays until the code restarts. Here the other tests need a good robot.
        Map<String, Alert> problems = field(ConfigProblems.class, "ALERTS");
        problems.values().forEach(alert -> alert.set(false));
        problems.clear();
    }

    /**
     * Changes what the device under {@code owner} says, until the returned Runnable is run.
     * {@code type} is its IO interface. {@code inputs} gets true while the device is spoiled.
     */
    @SuppressWarnings("unchecked")
    private static <T> Runnable spoil(Object owner, Class<?> type, BiConsumer<T, Boolean> inputs) {
        Object real = field(owner, "io");
        boolean[] on = {true};
        Object spoiled = Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[] {type}, (proxy, method, args) -> {
            Object result = method.invoke(real, args);
            if (method.getName().equals("updateInputs")) {
                inputs.accept((T) args[0], on[0]);
            }
            return result;
        });
        setIo(owner, spoiled);
        return () -> {
            on[0] = false;
            h.run(Constants.LOOP_PERIOD_SECS);
            setIo(owner, real);
        };
    }

    private static void setIo(Object owner, Object io) {
        try {
            var f = owner.getClass().getDeclaredField("io");
            f.setAccessible(true);
            f.set(owner, io);
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
    }

    /** With this fault Ready is off and an alert says {@code text}; without it both are fine again. */
    private static void assertNamed(Runnable repair, String text) {
        try {
            h.run(0.04);
            assertTrue(alerts().contains(text), text + " is missing in: " + alerts());
            assertFalse(ready(), text);
        } finally {
            repair.run();
        }
        h.run(0.04);
        assertFalse(alerts().contains(text), alerts());
        assertTrue(ready(), alerts());
    }

    private static Module module(int index) {
        Module[] modules = field(h.robot.swerve, "modules");
        return modules[index];
    }

    @Test
    void aSwerveModuleThatDoesNotWorkIsNamed() {
        assertNamed(DashboardAlertsTest.<ModuleIO.ModuleIOInputs>spoil(module(1), ModuleIO.class,
            (in, on) -> in.driveConnected &= !on), "Swerve module(s) not responding on CAN: FRONT_RIGHT");
        assertNamed(DashboardAlertsTest.<ModuleIO.ModuleIOInputs>spoil(module(2), ModuleIO.class,
            (in, on) -> in.steerLost = on), "does not know its angle: BACK_LEFT");
        assertFalse(h.robot.swerve.isDriveRefused(), "the other three still drive");
        assertNamed(DashboardAlertsTest.<ModuleIO.ModuleIOInputs>spoil(module(0), ModuleIO.class,
            (in, on) -> in.problem = on ? "test device 99 did not take its settings" : ""), "test device 99 did not take its settings");
    }

    @Test
    void aSilentMechanismIsNamed() {
        assertNamed(DashboardAlertsTest.<ArmIO.ArmIOInputs>spoil(field(h.robot, "arm"), ArmIO.class,
            (in, on) -> in.connected &= !on), "Motor(s) not responding on CAN: Arm");
    }

    /** HOLD and IDLE leave the climber where it is, so it has an alert of its own. */
    @Test
    void aClimberThatIsOutIsNamedWhileDisabled() {
        double travel = ClimberConstants.MAX_POSITION - ClimberConstants.MIN_POSITION;
        double limit = Math.max(ClimberConstants.RETRACTED, ClimberConstants.CLIMBED) + 0.1 * travel;
        double[] at = {ClimberConstants.RETRACTED};
        Runnable repair = DashboardAlertsTest.<ClimberIO.ClimberIOInputs>spoil(field(h.robot, "climber"), ClimberIO.class,
            (in, on) -> in.positionRotations = at[0]);
        try {
            for (double to : new double[] {limit - 0.02 * travel, limit + 0.02 * travel, ClimberConstants.EXTENDED,
                    ClimberConstants.CLIMBED, ClimberConstants.RETRACTED}) {
                while (Math.abs(to - at[0]) > 1e-9) { // not in one jump, which looks like a lost zero
                    at[0] += Math.max(-0.1 * travel, Math.min(0.1 * travel, to - at[0]));
                    h.run(Constants.LOOP_PERIOD_SECS);
                }
                h.run(0.04);
                assertEquals(to > limit, alerts().contains("The climber is still out"), "at " + to + ": " + alerts());
            }
        } finally {
            repair.run();
        }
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
