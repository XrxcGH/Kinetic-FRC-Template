package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.RobotHarness.Mode;
import frc.robot.util.DriveToPose;

/**
 * The robot stops when nothing drives it any more. A motor controller keeps the
 * last speed it was given, so an interrupted path used to leave the robot driving
 * until autonomous ended.
 */
class NobodyDrivesTest {

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }
    @BeforeEach void reset() { h.reset(RobotHarness.at(2, 4, 0)); }

    /** A straight 3 m path from (2, 4) to (5, 4). */
    private static Command path(double endSpeed) {
        return follow(2.0, 5.0, 0.0, endSpeed);
    }

    private static Command follow(double fromX, double toX, double startSpeed, double endSpeed) {
        PathPlannerPath path = new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(new Pose2d(fromX, 4, Rotation2d.kZero), new Pose2d(toX, 4, Rotation2d.kZero)),
            new PathConstraints(3.0, 4.0, 9.0, 12.0),
            new IdealStartingState(startSpeed, Rotation2d.kZero),
            new GoalEndState(endSpeed, Rotation2d.kZero));
        path.preventFlipping = true;
        return AutoBuilder.followPath(path);
    }

    private static void auto(Command routine) {
        h.customAuto = routine;
        h.setMode(Mode.AUTO);
    }

    /** Stopped now, and in the same place 5 s later. */
    private static void assertStaysStopped(String when) {
        assertEquals(0.0, h.speed(), 0.05, when);
        double x = h.pose().getX();
        h.run(5.0);
        assertEquals(x, h.pose().getX(), 0.05, when);
    }

    @Test
    void anInterruptedPathStops() {
        auto(Commands.race(path(0.0), Commands.waitSeconds(1.0)));
        h.run(0.9);
        assertTrue(h.speed() > 1.0, "the path drives first");
        h.run(1.0);
        assertStaysStopped("after the race ended the path");
    }

    @Test
    void aPathThatEndsMovingStopsDuringTheNextStep() {
        auto(Commands.sequence(path(1.5), Commands.waitSeconds(30.0)));
        h.run(4.0);
        assertTrue(h.pose().getX() > 4.5, "the path was driven");
        assertStaysStopped("while the wait runs, in the same auto");
    }

    @Test
    void anErrorInAStepStopsTheAutoAndNotTheRobotCode() {
        auto(Commands.deadline(
            Commands.waitSeconds(0.8).andThen(Commands.runOnce(() -> {
                throw new IllegalStateException("a broken named command (this error is part of the test)");
            })),
            path(0.0)));
        h.run(2.0);
        assertStaysStopped("after the error");
        h.setMode(Mode.TELEOP);
        h.driver.setLeftY(-1.0);
        h.driver.notifyNewData();
        h.run(1.0);
        assertTrue(h.speed() > 1.0, "teleop still works");
    }

    @Test
    void twoPathsWithAnActionBetweenDoNotStopInTheMiddle() {
        auto(Commands.sequence(follow(2, 5, 0, 1.5), Commands.runOnce(() -> {}), follow(5, 8, 1.5, 0)));
        double slowest = 99;
        while (h.pose().getX() < 4.0) {
            h.run(0.02);
        }
        while (h.pose().getX() < 6.0) {
            h.run(0.02);
            slowest = Math.min(slowest, h.speed());
        }
        assertTrue(slowest > 1.1, "slowest " + slowest + " m/s");
    }

    @Test
    void lettingGoOfTheStickStopsAndAutoAlignIsLeftAlone() {
        h.setMode(Mode.TELEOP);
        h.driver.setLeftY(-1.0);
        h.driver.notifyNewData();
        h.run(1.0);
        assertTrue(h.speed() > 1.0);
        h.releaseAll();
        h.run(1.0);
        assertStaysStopped("sticks released");

        Pose2d target = new Pose2d(h.pose().getX() + 1.0, 4, Rotation2d.kZero);
        CommandScheduler.getInstance().schedule(new DriveToPose(h.robot.swerve, target));
        h.run(3.0);
        assertEquals(target.getX(), h.pose().getX(), 0.1, "the command drove, with the sticks untouched");
    }

    @Test
    void aSingleDriveCallDoesNotKeepDriving() {
        h.setMode(Mode.TELEOP);
        h.setMode(Mode.AUTO); // "None": nothing drives
        h.robot.swerve.runVelocity(new ChassisSpeeds(2.0, 0, 0));
        h.run(1.0);
        assertStaysStopped("one call, then nothing");
    }
}
