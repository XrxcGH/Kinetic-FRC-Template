package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;

import com.pathplanner.lib.commands.PathPlannerAuto;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Smoke test: the entire robot wires up (every subsystem + the Superstructure
 * state machine construct, PathPlanner's AutoBuilder configures from the deploy
 * directory, and the Choreo trajectories load) and a few full robot loops run -
 * the command scheduler (for PathPlanner/SysId), the state machine
 * ({@code periodic()}), and the physics sim ({@code simulationPeriodic()}).
 *
 * The highest-value test in the project: it catches construction/wiring bugs,
 * missing vendor configs, and per-loop crashes on a laptop before the code ever
 * reaches a robot. (It does NOT catch duplicate CAN IDs or a missing deploy dir
 * by itself - sim CAN allocation and AutoBuilder both fail soft.) Keep it passing.
 */
class RobotContainerTest {

    @BeforeEach
    void setup(@TempDir Path project) throws Exception {
        TestDeploy.open(project);
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void teardown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
        TestDeploy.close();
    }

    @Test
    void robotWiresUpAndLoopsRun() {
        assertDoesNotThrow(() -> {
            RobotContainer robot = new RobotContainer();
            for (int i = 0; i < 5; i++) {
                CommandScheduler.getInstance().run();
                robot.periodic(); // steps the state machine + every subsystem IO (physics sim runs inside)
            }

            // Regression: autonomous can be enabled repeatedly in one power cycle.
            // Robot.autonomousInit calls getAutonomousCommand() on EVERY enable, so
            // it must never throw on a repeat call and must build a FRESH command
            // each time (WPILib forbids reusing a composed Command instance).
            assertNotNull(robot.getAutonomousCommand());
            assertNotNull(robot.getAutonomousCommand());
            // assertInstanceOf guards against buildAutoCommand's exception fallback
            // (Commands.none()) silently passing the distinct-instance check below.
            var first = assertInstanceOf(PathPlannerAuto.class, robot.buildAutoCommand(TestDeploy.STRAIGHT),
                "it must build a real PathPlannerAuto, not the error fallback");
            var second = assertInstanceOf(PathPlannerAuto.class, robot.buildAutoCommand(TestDeploy.STRAIGHT));
            assertNotSame(first, second, "each enable must get a fresh auto Command instance");
        });
    }
}
