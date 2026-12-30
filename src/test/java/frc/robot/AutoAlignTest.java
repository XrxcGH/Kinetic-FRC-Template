package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.pathplanner.lib.pathfinding.Pathfinding;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.RobotHarness.Mode;
import frc.robot.util.AutoAlign;

/** AutoAlign may fail to find a way, but it must never hold up the rest of an auto. */
class AutoAlignTest {

    private static final Pose2d START = RobotHarness.at(2, 2, 0);
    private static RobotHarness h;
    private boolean next;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }

    @BeforeEach
    void reset() {
        h.reset(START);
        next = false;
    }

    private void align(Pose2d target) {
        Command routine = AutoAlign.toPose(h.robot.swerve, target).andThen(Commands.runOnce(() -> next = true));
        h.customAuto = routine;
        h.setMode(Mode.AUTO);
    }

    private static double movedMeters() {
        return h.pose().getTranslation().getDistance(START.getTranslation());
    }

    @Test
    void aTargetOutsideTheFieldEndsAtOnce() {
        align(RobotHarness.at(-1, 2, 0));
        h.run(0.1);
        assertTrue(next);
        assertEquals(0.0, movedMeters(), 0.05);
    }

    @Test
    void withoutAPathItGivesUp() {
        Pathfinding.setPathfinder(new NoPath());
        align(RobotHarness.at(6, 2, 0));
        h.run(1.0);
        assertFalse(next, "a path may take a moment");
        h.run(2.0);
        assertTrue(next);
        assertEquals(0.0, movedMeters(), 0.05, "and it does not drive straight through what is in the way");
    }

    /** A pathfinder that never has an answer, as for a target inside an obstacle. */
    private static final class NoPath implements com.pathplanner.lib.pathfinding.Pathfinder {
        @Override public boolean isNewPathAvailable() { return false; }

        @Override
        public com.pathplanner.lib.path.PathPlannerPath getCurrentPath(
                com.pathplanner.lib.path.PathConstraints constraints, com.pathplanner.lib.path.GoalEndState goal) {
            return null;
        }

        @Override public void setStartPosition(Translation2d start) {}
        @Override public void setGoalPosition(Translation2d goal) {}

        @Override
        public void setDynamicObstacles(
                java.util.List<edu.wpi.first.math.Pair<Translation2d, Translation2d>> obstacles, Translation2d robot) {}
    }

    /** The whole of autonomous, not the 15 seconds of an older game. */
    @Test
    void aWaitStepMayTakeTheWholeAutonomous() {
        h.compose("action: Wait(18)");
        assertFalse(h.robot.autoComposer.report().contains("outside"), h.robot.autoComposer.report());
    }
}
