package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.AutoLogOutputManager;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Verifies that AdvantageKit ANNOTATION LOGGING ({@code @AutoLogOutput}) actually
 * fires - i.e. outputs are logged AUTOMATICALLY, not by hand. Every subsystem's
 * outputs, the {@code Superstructure} state, and the whole {@code Draggables/}
 * folder must be discovered by the {@code AutoLogOutputManager} (reachable from
 * the robot object graph and inside the {@code frc.robot} package) and written to
 * the log with zero manual {@code Logger.recordOutput} calls.
 *
 * <p>This locks in the reachability invariant the annotation scan depends on: if a
 * future refactor hides a subsystem from the graph, or someone annotates an
 * unreachable / unsupported field, the corresponding key stops appearing and this
 * test fails loudly instead of the data silently vanishing from the log.
 *
 * <p>It drives the logger through the same public hooks {@code LoggedRobot} uses
 * ({@link Logger.AdvancedHooks}) so no real robot base class is needed.
 *
 * <p>SINGLE-SHOT: this class must keep exactly ONE test method. AdvantageKit's
 * Logger cannot restart within a JVM (its receiver thread is one-shot), so a
 * second {@code @Test} here would crash; put new tests in their own class
 * (build.gradle forks one JVM per class).
 */
class AutoLogOutputTest {

    /** AdvantageKit stores {@code @AutoLogOutput} values under this table prefix. */
    private static final String OUT = "/RealOutputs/";

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void teardown() {
        Logger.end();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
    }

    @Test
    void annotatedOutputsAreLoggedAutomatically() throws InterruptedException {
        // Capture every key the logger publishes to its data receivers.
        Set<String> loggedKeys = ConcurrentHashMap.newKeySet();
        Logger.addDataReceiver(table -> loggedKeys.addAll(table.getAll(false).keySet()));

        // Start the logger without a LoggedRobot on the stack (test harness), then
        // register the robot graph exactly like LoggedRobot.startCompetition() does.
        Logger.AdvancedHooks.disableRobotBaseCheck();
        Logger.start();

        RobotContainer container = new RobotContainer();
        AutoLogOutputManager.addObject(container);

        // Run a few full cycles; invokePeriodicAfterUser() runs the annotation
        // callbacks and flushes the table to the receiver each loop.
        for (int i = 0; i < 3; i++) {
            Logger.AdvancedHooks.invokePeriodicBeforeUser();
            container.periodic();
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        }

        String[] expected = {
            // The "Draggables" folder for AdvantageScope 3D use.
            OUT + "Draggables/RobotPose",
            OUT + "Draggables/RobotPose3d",
            OUT + "Draggables/Components",
            OUT + "Draggables/ZeroedComponents",
            OUT + "Draggables/AimTarget",
            OUT + "Draggables/AutoPreview",
            OUT + "Draggables/ActivePath",
            OUT + "Draggables/TargetPose",
            // The state machine.
            OUT + "Superstructure/State",
            OUT + "Superstructure/ShotDistance",
            // The "why won't it shoot" flags. These answer a question that is
            // otherwise unanswerable after the match, so they must reach the log.
            OUT + "Superstructure/ShotInTableRange",
            OUT + "Turret/TargetClamped",
            OUT + "Intake/Jammed",
            OUT + "Intake/Unjamming",
            // One representative autologged output from every mechanism...
            OUT + "Elevator/TargetInches",
            OUT + "Arm/TargetDeg",
            OUT + "Wrist/AtTarget",
            OUT + "Turret/TargetDeg",
            OUT + "Shooter/AtSpeed",
            OUT + "Intake/Deployed",
            OUT + "Indexer/CommandedSpeed",
            OUT + "EndEffector/CommandedSpeed",
            OUT + "Climber/TargetRotations",
            OUT + "Vision/HasTarget",
            // Vision triage keys from the reject-reason pipeline.
            OUT + "Vision/RejectCounts",
            OUT + "Vision/AcceptedPoses",
            OUT + "Vision/LastRejectReasons",
            // ...and the AdvantageKit-native drivetrain.
            OUT + "Swerve/Pose",
            OUT + "Swerve/ModuleStates",
            OUT + "Swerve/OdometryOnlyPose",
            OUT + "Swerve/VisionDivergenceMeters",
        };

        // The receiver drains on a background thread; wait (bounded) for it.
        long deadline = System.currentTimeMillis() + 5000;
        while (System.currentTimeMillis() < deadline
                && !loggedKeys.containsAll(Arrays.asList(expected))) {
            Thread.sleep(20);
        }

        for (String key : expected) {
            assertTrue(loggedKeys.contains(key),
                "Expected AdvantageKit to AUTO-log output key (is the object still reachable "
                    + "from the robot graph and annotated with @AutoLogOutput?): " + key);
        }
    }
}
