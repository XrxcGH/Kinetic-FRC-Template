package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.List;

import com.pathplanner.lib.path.PathPlannerPath;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;

/**
 * Guards the auto path-resolution that powers BOTH the Elastic auto-path preview
 * (shown while disabled) and the autonomous start-pose seeding. If a shipped
 * {@code .auto} / {@code .traj} file drifts, or the option-name handling breaks,
 * the preview/seed silently stops working - this catches it first.
 *
 * @see RobotContainer#loadAutoPaths
 * @see RobotContainer#getAutoPreviewPoses
 */
class AutoPreviewTest {

    @BeforeEach
    void setup(@TempDir Path project) throws Exception {
        TestDeploy.open(project);
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void teardown() {
        HAL.shutdown();
        TestDeploy.close();
    }

    @Test
    void pathPlannerAutoResolvesToDrawablePoses() {
        List<PathPlannerPath> paths = RobotContainer.loadAutoPaths(TestDeploy.STRAIGHT);
        assertFalse(paths.isEmpty(), "the auto should resolve to at least one path");

        List<Pose2d> poses = paths.get(0).getPathPoses();
        assertTrue(poses.size() > 1, "A previewable path needs multiple poses, got " + poses.size());
    }

    @Test
    void choreoOptionResolvesToDrawablePoses() {
        List<PathPlannerPath> paths = RobotContainer.loadAutoPaths("Choreo: " + TestDeploy.CHOREO);
        assertFalse(paths.isEmpty(), "the option should resolve to the trajectory");
        assertTrue(paths.get(0).getPathPoses().size() > 1, "Choreo path should have multiple poses");
    }

    @Test
    void unknownAndNullOptionsResolveToEmptyInsteadOfThrowing() {
        // "None" (the default chooser option) and a null selection must degrade to an
        // empty preview rather than throwing, so the dashboard loop never breaks.
        assertTrue(RobotContainer.loadAutoPaths("None").isEmpty());
        assertTrue(RobotContainer.loadAutoPaths(null).isEmpty());
    }
}
