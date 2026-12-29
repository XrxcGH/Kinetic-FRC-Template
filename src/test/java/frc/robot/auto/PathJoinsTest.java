package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.TestDeploy;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.Swerve;

/** Which gaps between two paths are found, and which autos must never be refused. */
class PathJoinsTest {

    // A ends at (5, 4), and B starts at (2, 4), 3 m away. BACK goes from the one to the other.
    private static final String A = path(TestDeploy.STRAIGHT);
    private static final String B = path(TestDeploy.STRAFE);
    private static final String BACK = path(TestDeploy.BACK);
    private static final String WAIT = "{\"type\": \"wait\", \"data\": {\"waitTime\": 1.0}}";
    private static final String STANDS = named("PathJoinsTest stands");
    private static final String DRIVES = named("PathJoinsTest drives");

    @BeforeAll
    static void build(@TempDir Path project) throws Exception {
        TestDeploy.open(project);
        TestDeploy.path("Near", 5.2, 4.0, 7.0, 4.0, 0.5, "");
        assertTrue(HAL.initialize(500, 0));
        Swerve swerve = new Swerve(new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {},
            new ModuleIO() {});
        NamedCommands.registerCommand("PathJoinsTest stands", Commands.none());
        NamedCommands.registerCommand("PathJoinsTest drives", Commands.runOnce(() -> { }, swerve));
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
        TestDeploy.close();
    }

    private static String path(String name) {
        return "{\"type\": \"path\", \"data\": {\"pathName\": \"" + name + "\"}}";
    }

    private static String named(String name) {
        return "{\"type\": \"named\", \"data\": {\"name\": \"" + name + "\"}}";
    }

    private static String group(String type, String... commands) {
        return "{\"type\": \"" + type + "\", \"data\": {\"commands\": [" + String.join(",", commands) + "]}}";
    }

    private static String check(String... commands) throws Exception {
        return PathJoins.problemInAuto("{\"command\": " + group("sequential", commands) + ", \"choreoAuto\": false}");
    }

    private static void refused(String... commands) throws Exception {
        assertEquals("the end of 'Fixture Straight' is 3.0 m from the start of 'Fixture Strafe'. "
            + "Make the two paths join, or put a path between them.", check(commands), String.join("\n", commands));
    }

    private static void accepted(String... commands) throws Exception {
        assertEquals("", check(commands), String.join("\n", commands));
    }

    /** PathPlanner takes a typed speed far below the free speed for friction, until the motors have no force left. */
    @Test
    void aTypedTopSpeedThatIsTooLowIsNamedAndNotThePath() throws Exception {
        TestDeploy.path("Too Slow", 2.0, 4.0, 5.0, 4.0, 1.0, "");
        TestDeploy.path("No Time", 3.0, 4.0, 3.2, 4.0, 0.1, "");
        TestDeploy.path("Quick", 3.0, 4.0, 3.4, 4.0, 0.15, ""); // 0.4 to 0.5 s with the shipped robot
        TestDeploy.change("paths/Quick.path", "\"maxAcceleration\": 4.0", "\"maxAcceleration\": 9.0");
        RobotConfig robot = Swerve.pathPlannerConfig();
        ModuleConfig is = robot.moduleConfig;
        RobotConfig slow = new RobotConfig(robot.massKG, robot.MOI, new ModuleConfig(is.wheelRadiusMeters,
            0.1 * Resolved.Swerve.theoreticalMaxSpeedMps(), is.wheelCOF, is.driveMotor, is.driveCurrentLimit, 1),
            robot.moduleLocations);
        String problem = PathJoins.noTime(PathPlannerPath.fromPathFile("Too Slow"), slow);
        assertTrue(problem.contains("SwerveConstants.MAX_LINEAR_SPEED_MPS"), problem);
        assertTrue(!problem.contains("longer"), problem);
        assertTrue(problem.contains("DRIVE_CURRENT_LIMIT"), problem);
        assertEquals("", PathJoins.noForce(is));
        double all = is.driveMotor.getTorque(is.driveCurrentLimit);
        for (double lost : new double[] {0.9, 1.0}) { // that part of the torque is lost, so a tenth is left, or nothing
            ModuleConfig module = new ModuleConfig(is.wheelRadiusMeters,
                is.driveMotor.getSpeed(lost * all, 12.0) * is.wheelRadiusMeters, is.wheelCOF, is.driveMotor, is.driveCurrentLimit, 1);
            assertEquals(lost == 1.0, !PathJoins.noForce(module).isEmpty(), lost + " of the torque is lost");
        }

        problem = PathJoins.noTime(PathPlannerPath.fromPathFile("No Time"), robot);
        assertTrue(problem.contains("Make the path longer"), problem);
        assertEquals("", PathJoins.noTime(PathPlannerPath.fromPathFile("Quick"), robot), "a short time is a time");
    }

    @Test
    void aGapIsFoundWhateverStandsBetweenThePaths() throws Exception {
        refused(A, B);
        refused(A, WAIT, STANDS, named("Not Registered"), named(""), B);
        refused(A, group("parallel", WAIT, STANDS), group("race", WAIT, STANDS), group("deadline", WAIT, STANDS), B);
        refused(BACK, A, B);
        refused(A, B, A, path("Near"), B); // the first gap is the one that is named
    }

    @Test
    void aGapIsFoundInsideAndBesideGroups() throws Exception {
        refused(group("sequential", A), group("sequential", WAIT, B));
        refused(group("parallel", A, WAIT), group("parallel", WAIT, B));
        refused(group("deadline", A, STANDS), B);
        refused(A, group("race", WAIT, B));
        refused(A, group("deadline", WAIT, B));
        refused(group("race", group("sequential", A, B), WAIT)); // B only starts when A came to its end
        refused(group("race", A), B);
    }

    @Test
    void pathsThatJoinAreAccepted() throws Exception {
        accepted(A);
        accepted(A, BACK, B);
        accepted(A, WAIT, STANDS, BACK, group("parallel", B, STANDS));
        accepted(A, path("Near")); // 0.2 m apart
    }

    /** Nobody can know where the robot is then, so the auto may well be right. */
    @Test
    void whatCannotBeKnownIsNotRefused() throws Exception {
        accepted(A, DRIVES, B);
        accepted(A, group("parallel", WAIT, DRIVES), B);
        accepted(A, group("parallel", group("sequential", STANDS, DRIVES), WAIT), B);
        accepted(group("race", A, WAIT), B);
        accepted(group("deadline", WAIT, A), B);
        accepted(group("race", group("sequential", WAIT, A), STANDS), B);
        accepted(A, group("sometype"), DRIVES, B);
        accepted();
    }
}
