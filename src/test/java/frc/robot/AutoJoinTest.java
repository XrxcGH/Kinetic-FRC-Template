package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.util.List;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.RobotHarness.Mode;
import frc.robot.auto.AutoAction;
import frc.robot.auto.AutoComposer;
import frc.robot.subsystems.swerve.Swerve;

/**
 * The paths of an auto must join. Where they do not, the path controller took the
 * whole gap for an error and drove it at the top speed of the robot: "Test - Full
 * Suite" went back 3 m at 6 m/s between two paths that are limited to 3 m/s.
 *
 * <p>And every path must really be driven: PathPlanner plans one of 0.2 m to take no time.
 */
class AutoJoinTest {

    private static final String FULL_SUITE = "Test - Full Suite";
    private static final String GAP = "path: Test - Straight 3m\naction: Wait(0.5)\npath: Test - Strafe 2m";

    private static RobotHarness h;
    private static double turnedDeg; // by the auto that fastest() ran, counterclockwise

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }
    @BeforeEach void reset() { h.reset(new Pose2d()); }

    /** Runs the auto to its end, and returns the highest speed on the way, m/s. */
    private static double fastest(double maxSeconds) {
        double fastest = 0.0;
        turnedDeg = 0.0;
        h.setMode(Mode.AUTO);
        for (double t = 0.0; t < maxSeconds; t += Constants.LOOP_PERIOD_SECS) {
            Rotation2d before = h.pose().getRotation();
            h.run(Constants.LOOP_PERIOD_SECS);
            turnedDeg += t == 0.0 ? 0.0 : h.pose().getRotation().minus(before).getDegrees(); // the start sets the pose
            fastest = Math.max(fastest, h.speed());
            if (t > 0.1 && CommandScheduler.getInstance().requiring(h.robot.swerve) == null) {
                return fastest;
            }
        }
        return fastest;
    }

    private static boolean shipped(String name) {
        return name.startsWith("Test - ") || name.equals("Example Auto") || name.equals("Example Path.path");
    }

    @Test
    void thePathsOfEveryShippedAutoJoin() {
        List<String> autos = AutoBuilder.getAllAutoNames();
        assertTrue(autos.contains(FULL_SUITE), "found " + autos);
        for (String auto : autos) {
            assertEquals("", RobotContainer.autoFileProblem(auto)); // also for the autos of your team
            if (!shipped(auto)) {
                continue; // the robot allows more than the rest of this test
            }
            List<PathPlannerPath> paths = RobotContainer.loadAutoPaths(auto);
            for (int i = 1; i < paths.size(); i++) {
                PathPlannerPath from = paths.get(i - 1);
                PathPlannerPath to = paths.get(i);
                String join = auto + ": '" + from.name + "' to '" + to.name + "'";
                assertEquals(0.0, from.getPoint(from.numPoints() - 1).position.getDistance(to.getPoint(0).position),
                    0.01, join + ", m");
                Rotation2d end = from.getGoalEndState().rotation();
                assertEquals(0.0, end.minus(to.getIdealStartingState().rotation()).getDegrees(), 1.0, join + ", degrees");
            }
        }
    }

    @Test
    void everyShippedPathTakesTime() throws Exception {
        File[] files = new File(Filesystem.getDeployDirectory(), "pathplanner/paths").listFiles();
        assertTrue(files.length > 0);
        for (File file : files) {
            if (!shipped(file.getName())) {
                continue;
            }
            PathPlannerPath path = PathPlannerPath.fromPathFile(file.getName().replace(".path", ""));
            double seconds = path.generateTrajectory(new ChassisSpeeds(), path.getIdealStartingState().rotation(),
                Swerve.pathPlannerConfig()).getTotalTimeSeconds();
            assertTrue(seconds > 0.5, path.name + " takes " + seconds + " s");
        }
    }

    @Test
    void rotateInPlaceTurnsTheRobot() {
        h.select("Test - Rotate In Place");
        fastest(10.0);
        System.out.println("[AutoJoinTest] Rotate In Place: " + turnedDeg + " degrees");
        assertEquals(270.0, turnedDeg, 5.0);
    }

    @Test
    void theFullSuiteKeepsToTheSpeedOfItsPaths() {
        for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
            h.reset(new Pose2d());
            h.alliance(station);
            h.select(FULL_SUITE);
            List<Pose2d> path = h.robot.getAutoPreviewPoses();
            double fastest = fastest(40.0);
            System.out.println("[AutoJoinTest] Full Suite on " + station + ": " + fastest + " m/s");
            assertTrue(fastest > 2.0, "it drives: " + fastest);
            assertEquals(360.0, turnedDeg, 10.0, "270 degrees, and 90 more on the way back");
            assertTrue(fastest < 3.0 + 0.3, "the paths are limited to 3 m/s, and it drove " + fastest);
            assertEquals(0.0, h.pose().getTranslation().getDistance(path.get(path.size() - 1).getTranslation()), 0.15);
        }
    }

    @Test
    void aComposedRoutineWithAGapIsRefused() {
        h.type(GAP);
        String report = h.robot.autoComposer.report();
        h.select(AutoComposer.OPTION_NAME);
        double fastest = fastest(6.0);
        System.out.println("[AutoJoinTest] composed routine with a gap: " + fastest + " m/s");
        assertTrue(fastest < 0.05, "it must stand still, and it drove " + fastest + " m/s");
        assertFalse(h.robot.autoComposer.isValid());
        assertFalse(report.contains("READY"), report);
        assertTrue(report.contains("line 3: the end of 'Test - Straight 3m' is 3.0 m from the start of "
            + "'Test - Strafe 2m'"), report);
    }

    @Test
    void aComposedRoutineThatJoinsIsAccepted() {
        h.compose("path: Test - Straight 3m\naction: Wait(0.5)\npath: Test - Back To Strafe\n"
            + "action: Hold\npath: Test - Strafe 2m");
        // An action that drives ends where the robot code cannot know, so there is nothing to refuse.
        h.robot.autoComposer.register(AutoAction.named("DriveBack", "Drives back to the start.")
            .build(() -> Commands.runOnce(() -> { }, h.robot.swerve)));
        h.compose(GAP.replace("Wait(0.5)", "DriveBack"));
    }

    @Test
    void aComposedRoutineThatCannotBeBuiltIsRefused() {
        h.robot.autoComposer.register(AutoAction.named("Broken", "Has a mistake in its code.")
            .build(() -> { throw new IllegalStateException("no target"); }));
        h.type("path: Test - Straight 3m\naction: Broken");
        String report = h.robot.autoComposer.report();
        assertFalse(report.contains("READY"), report);
        assertTrue(report.contains("line 2: 'Broken' cannot be built (no target)"), report);
    }

    /** A collision, or a path that was skipped: the robot goes back to its path, and does not race there. */
    @Test
    void aRobotFarFromItsPathComesBackSlowly() throws Exception {
        h.robot.swerve.resetPose(RobotHarness.at(5, 4, 0));
        h.customAuto = AutoBuilder.followPath(PathPlannerPath.fromPathFile("Test - Strafe 2m"));
        double fastest = fastest(4.0);
        System.out.println("[AutoJoinTest] 3 m from the path: " + fastest + " m/s");
        assertTrue(fastest < 3.0 + 1.5 + 0.1, "3 m/s for the path and 1.5 m/s to come back, and it drove " + fastest);
    }
}
