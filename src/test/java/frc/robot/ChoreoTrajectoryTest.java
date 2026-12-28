package frc.robot;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;

import com.pathplanner.lib.path.PathPlannerPath;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;

/**
 * Proves the Choreo integration end to end: a real {@code .traj} file in
 * {@code deploy/choreo} (a copy of it, see {@link TestDeploy}) is parsed by PathPlanner's Choreo loader
 * ({@link PathPlannerPath#fromChoreoTrajectory}). This is the regression net
 * for the "PathPlanner + Choreo" dual-autonomous setup - if the file schema or
 * the loader ever drifts, this fails before it reaches a robot.
 */
class ChoreoTrajectoryTest {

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
    void aChoreoTrajectoryLoads() throws Exception {
        PathPlannerPath path = PathPlannerPath.fromChoreoTrajectory(TestDeploy.CHOREO);
        assertNotNull(path, "the Choreo trajectory should load");
        assertTrue(path.numPoints() > 1,
            "Loaded Choreo path should have multiple points, got " + path.numPoints());
        assertTrue(path.getStartingHolonomicPose().isPresent(),
            "Choreo swerve path should expose a holonomic starting pose");
    }
}
