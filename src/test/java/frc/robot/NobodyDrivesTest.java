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
import frc.robot.Superstructure.SuperState;
import frc.robot.auto.AutoGuard;
import frc.robot.auto.PathJoins;
import frc.robot.subsystems.swerve.Swerve;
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

    /** What a full stick gives, with the team's own DRIVE_SPEED_SCALE. */
    private static double top() {
        return Swerve.pathPlannerConfig().moduleConfig.maxDriveVelocityMPS * Constants.OperatorConstants.DRIVE_SPEED_SCALE;
    }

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
        assertTrue(h.speed() > 0.35 * top(), "teleop still works");
    }

    /** The actions only set a state, so without a safe state the shooter would run on. */
    @Test
    void anAutoThatIsCutShortAlsoStopsTheMechanisms() {
        auto(Commands.sequence(
            Commands.runOnce(() -> h.robot.setStateForTest(SuperState.SHOOT)),
            Commands.waitSeconds(0.5),
            Commands.runOnce(() -> {
                throw new IllegalStateException("a broken step (this error is part of the test)");
            })));
        h.run(0.3);
        assertTrue(h.robot.shooterTargetRps() > 0.0, "the shooter runs first");
        h.run(0.5);
        assertMechanismsOff();

        h.reset(RobotHarness.at(2, 4, 0));
        auto(Commands.runOnce(() -> h.robot.setStateForTest(SuperState.SHOOT)).andThen(follow(2, 14, 0, 0)));
        h.run(0.5);
        assertTrue(h.robot.shooterTargetRps() > 0.0);
        h.camera.seen = () -> new Pose2d(h.pose().getX() + 3.0, 6.5, h.pose().getRotation());
        h.run(1.0);
        assertMechanismsOff();
    }

    private static void assertMechanismsOff() {
        assertEquals(SuperState.IDLE, h.robot.superstructureState());
        assertEquals(0.0, h.robot.shooterTargetRps());
        assertEquals(0.0, h.robot.indexerSpeed());
    }

    @Test
    void anAutoThatEndsByItselfKeepsItsState() {
        auto(Commands.runOnce(() -> h.robot.setStateForTest(SuperState.AIM)));
        h.run(0.5);
        assertEquals(SuperState.AIM, h.robot.superstructureState());
    }

    @Test
    void anErrorInTheStopQuestionItselfAlsoOnlyEndsTheAuto() {
        h.setMode(Mode.TELEOP); // first: WPILib does not start a command while the robot is disabled
        CommandScheduler.getInstance().schedule(new AutoGuard(Commands.run(() -> {}), () -> {
            throw new IllegalStateException("part of the test");
        }, () -> h.robot.setStateForTest(SuperState.HOLD)));
        h.run(0.1);
        assertEquals(SuperState.HOLD, h.robot.superstructureState(), "it stopped, and the robot code runs on");
    }

    @Test
    void twoPathsWithAnActionBetweenDoNotStopInTheMiddle() {
        auto(Commands.sequence(follow(2, 5, 0, 1.5), Commands.runOnce(() -> {}), follow(5, 8, 1.5, 0)));
        double slowest = 99;
        for (int loops = 0; h.pose().getX() < 6.0; loops++) {
            // A robot that never gets there must fail the test, and not run it forever.
            assertTrue(loops < 500, () -> "the robot did not get to the end of the path in 10 s. "
                + PathJoins.noForce(Swerve.pathPlannerConfig().moduleConfig));
            h.run(0.02);
            if (h.pose().getX() > 4.0) {
                slowest = Math.min(slowest, h.speed());
            }
        }
        assertTrue(slowest > 1.1, "slowest " + slowest + " m/s");
    }

    @Test
    void lettingGoOfTheStickStopsAndAutoAlignIsLeftAlone() {
        h.setMode(Mode.TELEOP);
        h.driver.setLeftY(-1.0);
        h.driver.notifyNewData();
        h.run(1.0);
        assertTrue(h.speed() > 0.35 * top());
        h.releaseAll();
        h.run(1.0);
        assertStaysStopped("sticks released");

        Pose2d target = new Pose2d(h.pose().getX() + 1.0, 4, Rotation2d.kZero);
        CommandScheduler.getInstance().schedule(new DriveToPose(h.robot.swerve, target));
        h.run(3.0);
        assertEquals(target.getX(), h.pose().getX(), 0.2, "the command drove, with the sticks untouched"); // 1 m, and a NEO with a high gear is less exact
    }

    /** AutoAlign's last step, toward a place far down the field. */
    private static Command align() {
        h.setMode(Mode.TELEOP);
        Command command = new DriveToPose(h.robot.swerve, RobotHarness.at(12, 4, 0));
        CommandScheduler.getInstance().schedule(command);
        h.run(1.0);
        assertTrue(command.isScheduled() && h.speed() > 0.66 * DriveToPose.MAX_SPEED_MPS, "it drives by itself first");
        return command;
    }

    @Test
    void aStickTakesOverFromAutoAlign() {
        Command command = align();
        h.driver.setLeftY(1.0); // pulled back
        h.driver.notifyNewData();
        h.run(1.5);
        assertTrue(!command.isScheduled(), "the stick ends the command");
        assertTrue(h.robot.swerve.getRobotRelativeSpeeds().vxMetersPerSecond < -0.35 * top(), "and the robot follows it");
    }

    @Test
    void aBrakesDuringAutoAlign() {
        Command command = align();
        h.driver.setRawButton(1, true); // A
        h.driver.notifyNewData();
        h.run(1.0);
        assertTrue(!command.isScheduled(), "A ends the command");
        assertStaysStopped("with A held");
    }

    @Test
    void aFullStickGivesTheScaledTopSpeedAndASmallOneNothing() {
        h.setMode(Mode.TELEOP);
        double rest = Constants.OperatorConstants.TRANSLATION_DEADBAND / 2; // in each axis: inside the deadband
        h.driver.setLeftY(-rest);
        h.driver.setLeftX(-rest);
        h.driver.notifyNewData();
        h.run(1.0);
        assertEquals(0.0, h.speed(), 0.01, "a stick at rest does not creep");

        double top = top();
        h.driver.setLeftX(0.0);
        h.driver.setLeftY(-1.0);
        h.driver.notifyNewData();
        h.run(1.5);
        assertEquals(top, h.speed(), 0.1 * top, "forward");
        h.driver.setLeftY(0.0);
        h.driver.setLeftX(-1.0);
        h.driver.notifyNewData();
        h.run(1.5);
        assertEquals(top, h.speed(), 0.1 * top, "sideways");
    }

    @Test
    void autoAlignKeepsItsSpeedLimitAndGivesUpInTime() {
        h.setMode(Mode.TELEOP);
        Command command = new DriveToPose(h.robot.swerve, RobotHarness.at(12, 4, 0)); // 10 m: too far to arrive
        CommandScheduler.getInstance().schedule(command);
        double fastest = 0.0;
        for (int i = 0; i < Math.round((DriveToPose.TIMEOUT_SECONDS - 0.2) / Constants.LOOP_PERIOD_SECS); i++) {
            h.run(Constants.LOOP_PERIOD_SECS);
            fastest = Math.max(fastest, h.speed());
        }
        assertTrue(command.isScheduled(), "still trying");
        assertTrue(fastest > 0.66 * DriveToPose.MAX_SPEED_MPS && fastest < 1.13 * DriveToPose.MAX_SPEED_MPS,
            "fastest " + fastest + " m/s");
        h.run(0.4);
        assertTrue(!command.isScheduled(), "it gave up in time");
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
