package frc.robot;

import static frc.robot.Constants.AutoConstants.MAX_START_ERROR_METERS;
import static frc.robot.TestDeploy.STRAIGHT; // ends at (5, 4)
import static frc.robot.TestDeploy.auto;
import static frc.robot.TestDeploy.change;
import static frc.robot.TestDeploy.choreoAuto;
import static frc.robot.TestDeploy.follow;
import static frc.robot.TestDeploy.named;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Path;

import com.pathplanner.lib.auto.NamedCommands;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.RobotHarness.Mode;

/**
 * An auto with a mistake is named while the robot is disabled, and then the robot stands still.
 * The bad files are only in a temporary copy of the deploy folder.
 */
class BadAutoTest {
    private static final String MISSING_SPLIT = "Bad Split";

    @TempDir static Path project;
    private static RobotHarness h;

    @BeforeAll
    static void build() throws Exception {
        TestDeploy.open(project);
        double near = 5.0 - MAX_START_ERROR_METERS + 0.1; // STRAIGHT ends at 5 m
        straight("From Near", near, near - 2.0, 1.0, "");
        straight("From Far", near - 0.2, near - 2.2, 1.0, "");
        straight("Short", 3.0, 3.2, 0.1, "");
        straight("Half A Meter", 3.0, 3.5, 0.2, "");
        straight("Marker", 2.0, 5.0, 1.0, "{\"name\": \"m\", \"waypointRelativePos\": 0.5, \"endWaypointRelativePos\": null, "
            + "\"command\": " + named("Drives") + "}");
        auto("Small Gap", "sequential", follow(STRAIGHT), follow("From Near"));
        auto("Large Gap", "sequential", follow(STRAIGHT), follow("From Far"));
        auto("No Time", "sequential", follow("Short"));
        auto("With Marker", "sequential", follow("Marker"));
        auto("Beside", "parallel", follow(STRAIGHT), named("Drives"));
        auto("Old File", "sequential", follow(STRAIGHT));
        change("autos/Old File.auto", "2025.0", "2023.0");
        choreoAuto(MISSING_SPLIT, follow(TestDeploy.CHOREO + ".5")); // it has only split 0
        auto("Only Actions", "sequential", named("Hold"), named("Shoot"));
        auto("Only A Wait", "sequential", "{\"type\": \"wait\", \"data\": {\"waitTime\": 1.0}}");
        auto("Nothing", "sequential");
        auto("A Short Path", "sequential", follow("Half A Meter"));
        choreoAuto("With Choreo", follow(TestDeploy.CHOREO + ".0"));
        auto("Hot Reload", "sequential", follow(STRAIGHT));
        auto("Resets", "sequential", follow(STRAIGHT));
        change("autos/Resets.auto", "\"resetOdom\": false", "\"resetOdom\": true");
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        // The dashboard has kept this choice since before the code started.
        NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Auto Mode/selected").setString(MISSING_SPLIT);
        h = new RobotHarness();
        SmartDashboard.updateValues();
        h.robot.autoChooser.periodic(); // AdvantageKit's logger calls this on a robot
        assertEquals(MISSING_SPLIT, h.robot.autoChooser.get());
        h.run(0.1);
        assertTrue(h.robot.getAutoStartProblem().contains(MISSING_SPLIT));
        NamedCommands.registerCommand("Drives", Commands.runOnce(() -> { }, h.robot.swerve));
    }

    @AfterAll
    static void close() {
        h.close();
        TestDeploy.close();
    }

    /** Along y = 4. */
    private static void straight(String name, double from, double to, double handle, String marker) throws IOException {
        TestDeploy.path(name, from, 4.0, to, 4.0, handle, marker);
    }
    /** Selects the auto, enables it, and returns the highest speed, m/s. */
    private static double drive(String auto, String... because) {
        h.reset(new Pose2d());
        h.select(auto);
        h.run(0.1);
        String problem = h.robot.getAutoStartProblem();
        assertEquals(because.length == 0, problem.isEmpty(), auto + ": " + problem);
        for (String text : because) {
            assertTrue(problem.contains(text), auto + ": " + problem);
        }
        h.setMode(Mode.AUTO);
        double fastest = 0.0;
        for (int i = 0; i < 100; i++) {
            h.run(Constants.LOOP_PERIOD_SECS);
            fastest = Math.max(fastest, h.speed());
        }
        return fastest;
    }

    private static void refused(String auto, String... because) {
        assertTrue(drive(auto, because) < 0.05, auto + " drives");
    }

    @Test
    void aGapIsRefusedFromTheTypedLimitOn() {
        assertTrue(drive("Small Gap") > 1.0);
        refused("Large Gap", "Large Gap", "the end of '" + STRAIGHT + "' is ", " m from the start of 'From Far'");
    }

    @Test
    void aChoreoSplitThatIsGoneDoesNotStopTheRobotCode() {
        refused(MISSING_SPLIT, MISSING_SPLIT, "a Choreo split that it uses is not in the .traj file");
        h.setMode(Mode.TELEOP);
        h.run(0.5);
    }

    @Test
    void anAutoThatCannotBeBuiltIsNamedBeforeTheMatch() {
        refused("With Marker", "cannot be built", "requires the swerve");
        refused("Beside", "cannot be built", "requires the swerve");
        refused("Old File", "PathPlanner cannot build 'Old File'");
        h.setMode(Mode.DISABLED);
        h.type("path: Marker");
        assertTrue(h.robot.autoComposer.report().contains("line 1: 'Marker' cannot be built"), h.robot.autoComposer.report());
    }

    @Test
    void aPathThatTakesNoTimeIsNamed() {
        refused("No Time", "plans 0 s for the path 'Short'");
        h.setMode(Mode.DISABLED);
        h.type("path: " + STRAIGHT + "\naction: Wait(0.5)\npath: " + TestDeploy.BACK + "\npath: Short");
        String report = h.robot.autoComposer.report();
        assertTrue(report.contains("WILL NOT RUN"), report);
        assertTrue(report.contains("line 4: PathPlanner plans 0 s for the path 'Short'"), report);
    }

    /** It would replace the heading the tags found with the start of the path. */
    @Test
    void anAutoThatResetsTheOdometryIsRefused() {
        refused("Resets", "Resets", "has Reset Odometry on", "Untick it in PathPlanner");
        // A robot without cameras sees this too.
        assertFalse(RobotContainer.autoFileProblem("Resets").contains("tags"));
    }

    /** PathPlanner's hot reload writes the file while the robot code runs, and the selection stays the same. */
    @Test
    void anAutoThatWasChangedAfterItWasSelectedIsCheckedAgain() throws IOException {
        h.reset(new Pose2d());
        h.select("Hot Reload");
        h.run(0.1);
        assertEquals("", h.robot.getAutoStartProblem());
        change("autos/Hot Reload.auto", "\"resetOdom\": false", "\"resetOdom\": true");
        h.setMode(Mode.AUTO);
        h.run(1.0);
        assertTrue(h.speed() < 0.05, "it drives");
        assertTrue(h.robot.getAutoStartProblem().contains("has Reset Odometry on"));
    }

    /** They are unusual, and nothing is wrong with them. */
    @Test
    void goodAutosAreNotRefused() {
        for (String auto : new String[] {"Only Actions", "Only A Wait", "Nothing", "With Choreo", "Choreo: " + TestDeploy.CHOREO}) {
            assertEquals("", RobotContainer.autoFileProblem(auto), auto);
        }
        assertTrue(drive("Only Actions") < 0.05);
        assertTrue(drive("A Short Path") > 0.5);
    }
}
