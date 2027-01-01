package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import frc.robot.RobotHarness.Mode;
import frc.robot.auto.AutoComposer;
import frc.robot.subsystems.vision.Vision.RejectReason;

/**
 * What the robot believes about where it is. One visible tag used to leave the
 * pose meters wrong, and autonomous then drove off at full speed.
 *
 * <p>The auto used here goes from (2, 4) to (5, 4).
 */
class VisionPoseTest {

    private static final String AUTO = TestDeploy.STRAIGHT;
    private static final String CHOREO = "Choreo: " + TestDeploy.CHOREO;
    private static final Pose2d START = RobotHarness.at(2, 4, 0);

    private static RobotHarness h;

    @BeforeAll
    static void build(@TempDir Path project) throws Exception {
        TestDeploy.open(project);
        h = new RobotHarness();
    }

    @AfterAll
    static void close() {
        h.close();
        TestDeploy.close();
    }

    @BeforeEach void reset() { h.reset(new Pose2d()); }

    private static double error(Pose2d truth) {
        return h.pose().getTranslation().getDistance(truth.getTranslation());
    }

    private static double turned(Pose2d truth) {
        return Math.abs(h.pose().getRotation().minus(truth.getRotation()).getDegrees());
    }

    private static int rejects(RejectReason reason) {
        return h.robot.visionForTest().getRejectCounts()[reason.ordinal()];
    }

    @Test
    void oneTagPlacesTheRobotWhileDisabled() {
        Pose2d truth = RobotHarness.at(4, 3, 180);
        for (int tags = 1; tags <= 2; tags++) {
            h.reset(new Pose2d());
            h.camera.tags = tags;
            h.camera.seen = () -> truth;
            h.run(1.0);
            assertEquals(0.0, error(truth), 0.05, tags + " tag(s)");
            assertEquals(0.0, turned(truth), 1.0, "the heading comes from the tags too");
            assertTrue(h.robot.visionForTest().hasRecentFix());
        }
    }

    /** The place is right but the robot faces the wrong way: an auto would drive off backward. */
    @Test
    void aWrongHeadingIsFixedWhileDisabled() {
        Pose2d truth = RobotHarness.at(0.3, 0.3, 180);
        h.camera.seen = () -> truth;
        h.run(1.0);
        assertEquals(0.0, turned(truth), 1.0);
    }

    @Test
    void afterAFixTheRobotSnapsOnlyWhenTheBypassTimeIsOver() {
        h.camera.seen = () -> START;
        h.run(1.0);
        Pose2d moved = RobotHarness.at(7, 5, 90); // carried across the field
        h.camera.seen = () -> moved;
        h.run(1.0);
        assertEquals(0.0, error(START), 0.05, "still waiting");
        assertFalse(h.robot.visionForTest().hasRecentFix(), "the tags dispute this pose");
        h.run(1.5);
        assertEquals(0.0, error(moved), 0.05, "snapped after the 2 s bypass");
    }

    @Test
    void aWrongFrameNeverMovesTheRobot() {
        // One wrong frame, then nothing.
        Pose2d wrong = RobotHarness.at(9, 6, 45);
        h.camera.seen = () -> wrong;
        h.run(0.02);
        h.camera.seen = () -> null;
        h.run(3.0);
        assertEquals(0.0, error(new Pose2d()), 0.05, "one wrong frame");

        // Wrong frames that do not agree with each other.
        int[] n = {0};
        h.camera.seen = () -> RobotHarness.at(3 + 2 * (n[0]++ % 4), 4, 0);
        h.run(3.0);
        assertEquals(0.0, error(new Pose2d()), 0.05, "frames that jump around");
        assertFalse(h.robot.visionForTest().hasRecentFix());
    }

    @Test
    void inTeleopOnlyThePositionSnaps() {
        h.robot.swerve.resetPose(START);
        h.setMode(Mode.TELEOP);
        Pose2d truth = RobotHarness.at(5, 5, 120);
        h.camera.seen = () -> truth;
        h.run(3.0);
        assertEquals(0.0, error(truth), 0.05);
        assertEquals(0.0, turned(START), 1.0, "the driver's forward must not turn");
        assertEquals(0.0, h.robot.swerve.getOdometryOnlyPose().getTranslation().getDistance(START.getTranslation()), 0.05,
            "the pose of the wheels alone shows how far the tags moved the robot");
    }

    @Test
    void theAutoRunsFromTheStartItSeesOrAssumes() {
        // No camera: the pose is set to the start of the path.
        h.select(AUTO);
        h.setMode(Mode.AUTO);
        h.run(0.1);
        assertEquals(0.0, error(START), 0.3);
        h.run(4.0);
        assertEquals(5.0, h.pose().getX(), 0.15);
        assertEquals(4.0, h.pose().getY(), 0.15);

        // One tag, robot a little beside the start: the tags are believed.
        h.reset(new Pose2d());
        h.select(AUTO);
        Pose2d beside = RobotHarness.at(2.1, 4.3, 0);
        h.camera.seen = () -> beside;
        h.run(1.0);
        h.camera.seen = () -> null;
        h.setMode(Mode.AUTO);
        h.run(0.04);
        assertEquals(0.0, error(beside), 0.1);
        h.run(4.0);
        assertEquals(5.0, h.pose().getX(), 0.15);
        assertEquals(4.0, h.pose().getY(), 0.15);
    }

    @Test
    void onRedTheAutoStartsAtTheMirroredStart() {
        h.alliance(AllianceStationID.Red1);
        h.select(AUTO);
        h.setMode(Mode.AUTO);
        h.run(0.04);
        Pose2d red = com.pathplanner.lib.util.FlippingUtil.flipFieldPose(START);
        assertEquals(0.0, error(red), 0.1);
        assertEquals(0.0, turned(red), 1.0);
    }

    @Test
    void theAutoDoesNotDriveWhenTheTagsPutTheRobotSomewhereElse() {
        h.select(AUTO);
        Pose2d elsewhere = RobotHarness.at(6, 7, 0);
        h.camera.seen = () -> elsewhere;
        h.run(1.0);
        assertTrue(h.robot.getAutoStartProblem().contains("will not drive"), "shown before the match");
        h.setMode(Mode.AUTO);
        h.run(3.0);
        assertEquals(0.0, error(elsewhere), 0.05, "it stands still");
    }

    /** The same check for every kind of auto, on both alliances. */
    @Test
    void theStartIsCheckedForChoreoAndComposedAutosToo() {
        h.compose("path: " + TestDeploy.STRAIGHT);
        for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
            for (String auto : new String[] {CHOREO, AutoComposer.OPTION_NAME, AUTO}) {
                h.reset(new Pose2d());
                h.alliance(station);
                h.select(auto);
                Pose2d start = h.robot.getAutoPreviewPoses().get(0);
                h.camera.seen = () -> start;
                h.run(1.0);
                assertEquals("", h.robot.getAutoStartProblem(), auto + " on " + station);
                Pose2d wrong = new Pose2d(start.getX(), start.getY() > 4 ? start.getY() - 3 : start.getY() + 3,
                    start.getRotation());
                h.camera.seen = () -> wrong;
                h.run(3.0);
                assertTrue(h.robot.getAutoStartProblem().contains("will not drive"), auto + " on " + station);
            }
        }
    }

    @Test
    void anAutoThatCannotBeReadSaysSo() {
        assertTrue(RobotContainer.autoFileProblem("No Such Auto").contains("cannot be read"));
        assertTrue(RobotContainer.autoFileProblem("Choreo: No Such File").contains("cannot be read"));
        assertEquals("", RobotContainer.autoFileProblem("None"));
        assertEquals("", RobotContainer.autoFileProblem(AUTO));
        assertEquals("", RobotContainer.autoFileProblem(CHOREO));
    }

    /** The tags moved the robot less than the bypass time ago: autonomous must not assume the path's start. */
    @Test
    void aFreshDisputeAlsoCountsWhenTheAutoStarts() {
        h.camera.seen = () -> START;
        h.run(1.0);
        h.select(AUTO);
        Pose2d elsewhere = RobotHarness.at(6, 7, 0);
        h.camera.seen = () -> elsewhere;
        h.run(0.5); // the pose has not snapped yet
        h.setMode(Mode.AUTO);
        h.run(3.0);
        assertTrue(h.speed() < 0.05);
        assertEquals(0.0, error(elsewhere), 0.05);
    }

    @Test
    void theAutoStopsWhenTheTagsKeepDisagreeingOnTheWay() {
        h.robot.swerve.resetPose(START);
        PathPlannerPath path = new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(START, RobotHarness.at(14, 4, 0)),
            new PathConstraints(3.0, 4.0, 9.0, 12.0), null, new GoalEndState(0.0, Rotation2d.kZero));
        path.preventFlipping = true;
        h.customAuto = AutoBuilder.followPath(path);
        h.setMode(Mode.AUTO);
        h.run(0.5);
        assertTrue(h.speed() > 0.5);
        h.camera.seen = () -> new Pose2d(h.pose().getX(), 7.0, h.pose().getRotation()); // 3 m off
        double from = h.pose().getX();
        int loops = 0;
        int decided = 0;
        while (h.speed() > 0.05 && loops < 100) {
            h.run(Constants.LOOP_PERIOD_SECS);
            loops++;
            if (CommandScheduler.getInstance().requiring(h.robot.swerve) != null) {
                decided = loops; // the auto still drives
            }
        }
        String how = String.format("the auto ended after %.2f s, and the robot stood after %.2f s and %.2f m",
            decided * Constants.LOOP_PERIOD_SECS, loops * Constants.LOOP_PERIOD_SECS, h.pose().getX() - from);
        System.out.println("[VisionPoseTest] pose 3 m wrong: " + how);
        assertTrue(decided * Constants.LOOP_PERIOD_SECS <= 0.4, how);
        // Simulated brakes: a Kraken stands after about 0.55 s, and a NEO after 0.9 s, or 1.1 s with a high gear.
        assertTrue(loops * Constants.LOOP_PERIOD_SECS <= 1.5, how);
        assertEquals(4.0, h.pose().getY(), 0.2, "and the pose did not move to the tags");
    }

    /** Where the robot really is. The wheels move it as they move the pose; a corrected pose does not. */
    private static Pose2d truth;
    private static double fastestSideways;

    private static void drive(double seconds) {
        for (int i = 0; i < Math.round(seconds / Constants.LOOP_PERIOD_SECS); i++) {
            h.run(Constants.LOOP_PERIOD_SECS);
            ChassisSpeeds speeds = ChassisSpeeds.fromRobotRelativeSpeeds(
                h.robot.swerve.getRobotRelativeSpeeds(), h.pose().getRotation());
            truth = new Pose2d(truth.getX() + speeds.vxMetersPerSecond * Constants.LOOP_PERIOD_SECS,
                truth.getY() + speeds.vyMetersPerSecond * Constants.LOOP_PERIOD_SECS, h.pose().getRotation());
            fastestSideways = Math.max(fastestSideways, Math.abs(speeds.vyMetersPerSecond));
        }
    }

    /** Placed 0.9 m beside the start (less with a smaller limit), and the first tag comes into view on the way. */
    @Test
    void aSloppyStartIsCorrectedGentlyOnTheWay() {
        double off = 0.9 * Math.min(1.0, Constants.AutoConstants.MAX_START_ERROR_METERS);
        for (int tags = 1; tags <= 2; tags++) {
            h.reset(new Pose2d());
            h.camera.tags = tags;
            h.select(AUTO);
            truth = RobotHarness.at(2, 4.0 + off, 0);
            fastestSideways = 0.0;
            h.setMode(Mode.AUTO);
            drive(0.1);
            assertEquals(off, error(truth), 0.1, "the start of the path is assumed");
            h.camera.seen = () -> truth;
            drive(1.0);
            assertTrue(h.speed() > 0.5, tags + " tag(s): the auto must not stop");
            drive(2.5);
            assertEquals(0.0, error(truth), 0.25, tags + " tag(s): the pose is corrected");
            assertTrue(truth.getY() < 4.0 + 0.67 * off, tags + " tag(s): the robot goes back to its path: " + truth);
            assertTrue(fastestSideways < 1.2, tags + " tag(s): no lunge, but " + fastestSideways + " m/s sideways");
        }
    }

    /** 5 s without a tag, and the wheels have slipped 0.8 m (less with a smaller limit). */
    @Test
    void driftAfterALongTimeWithoutTagsDoesNotStopTheAuto() {
        h.camera.seen = () -> START;
        h.run(1.0);
        h.camera.seen = () -> null;
        truth = RobotHarness.at(2, 4.0 + 0.8 * Math.min(1.0, Constants.VisionConstants.MAX_AUTO_CORRECTION_METERS), 0);
        fastestSideways = 0.0;
        h.customAuto = Commands.waitSeconds(5.0).andThen(AutoBuilder.buildAuto(AUTO));
        h.setMode(Mode.AUTO);
        drive(5.1);
        h.camera.seen = () -> truth;
        drive(1.0);
        assertTrue(h.speed() > 0.5, "the auto must not stop");
        drive(2.5);
        assertEquals(0.0, error(truth), 0.25);
        assertTrue(fastestSideways < 1.2, "no lunge, but " + fastestSideways + " m/s sideways");
    }

    @Test
    void aFewWrongFramesDoNothingInAutonomous() {
        h.robot.swerve.resetPose(START);
        h.customAuto = Commands.waitSeconds(20.0);
        h.setMode(Mode.AUTO);
        for (int frames : new int[] {1, 5}) {
            h.camera.seen = () -> RobotHarness.at(2, 4.9, 0);
            h.run(frames * Constants.LOOP_PERIOD_SECS);
            h.camera.seen = () -> null;
            h.run(3.0);
            assertEquals(0.0, error(START), 0.02, frames + " wrong frame(s)");
        }
    }

    /** Rejected, and by this name, and the pose stays. Returns how many were counted. */
    private static int rejectedAs(RejectReason reason) {
        int before = rejects(reason);
        h.run(0.2);
        assertEquals(reason.name(), h.robot.visionForTest().getLastRejectReasons()[0]);
        assertEquals(0.0, error(START), 0.01, reason.name());
        h.camera.seen = () -> START;
        h.camera.ambiguous = false;
        h.camera.height = 0.0;
        h.camera.timestamp = Double.NaN;
        h.run(0.1);
        return rejects(reason) - before;
    }

    @Test
    void framesThatCannotBeTrueAreRejectedByName() {
        h.robot.swerve.resetPose(START);
        h.camera.ambiguous = true;
        h.camera.seen = () -> START;
        assertEquals(10, rejectedAs(RejectReason.AMBIGUOUS));
        h.camera.height = 1.2;
        assertEquals(10, rejectedAs(RejectReason.BAD_HEIGHT));
        h.camera.seen = () -> new Pose2d(Double.NaN, 4, Rotation2d.kZero);
        assertEquals(10, rejectedAs(RejectReason.NOT_A_NUMBER));
        h.camera.seen = () -> RobotHarness.at(2.3, 4, 0);
        h.camera.timestamp = Timer.getTimestamp() + 20.0;
        rejectedAs(RejectReason.FUTURE_TIMESTAMP);
        h.robot.swerve.addVisionMeasurement(new Pose2d(Double.NaN, 4, Rotation2d.kZero), Timer.getTimestamp(),
            VecBuilder.fill(0.1, 0.1, 0.1));
        h.run(0.1);
        assertEquals(0.0, error(START), 0.05);
    }

    /** A frame stays published until the next one, and is still only one frame. */
    @Test
    void aFrameIsJudgedAndCountedOnce() {
        h.robot.swerve.resetPose(START);
        h.camera.seen = () -> RobotHarness.at(-3, 4, 0);
        h.camera.timestamp = Timer.getTimestamp();
        int before = rejects(RejectReason.OUT_OF_BOUNDS);
        int none = rejects(RejectReason.NO_OBSERVATION);
        h.run(0.2);
        h.camera.seen = () -> null;
        h.run(0.2);
        assertEquals(1, rejects(RejectReason.OUT_OF_BOUNDS) - before);
        assertEquals(none, rejects(RejectReason.NO_OBSERVATION), "a loop without a frame is not a rejection");

        // Refused because the robot was spinning: not accepted later, when it stands.
        h.setMode(Mode.TELEOP);
        h.driver.setRightX(1.0);
        h.driver.notifyNewData();
        h.run(1.0);
        Pose2d blurred = h.pose();
        h.camera.seen = () -> blurred;
        h.camera.timestamp = Timer.getTimestamp();
        h.run(0.04);
        assertEquals("ROTATING_TOO_FAST", h.robot.visionForTest().getLastRejectReasons()[0]);
        h.driver.setRightX(0.0);
        h.driver.notifyNewData();
        for (int i = 0; i < 20; i++) {
            h.run(0.02);
            assertEquals(0, h.robot.visionForTest().getAcceptedMeasurements(), "loop " + i);
        }
    }

    @Test
    void badFramesAreRejectedByName() {
        h.robot.swerve.resetPose(START);
        h.camera.seen = () -> START;
        h.camera.tagDistance = 5.0 * RobotHarness.FakeCamera.NEAR;
        int before = rejects(RejectReason.TOO_FAR);
        h.run(0.1);
        h.camera.tagDistance = RobotHarness.FakeCamera.NEAR;
        assertTrue(rejects(RejectReason.TOO_FAR) > before, "a tag too far away");

        h.camera.seen = () -> RobotHarness.at(-3, 4, 0);
        before = rejects(RejectReason.OUT_OF_BOUNDS);
        h.run(1.0);
        assertTrue(rejects(RejectReason.OUT_OF_BOUNDS) > before, "outside the field");

        h.camera.seen = () -> RobotHarness.at(4, 4, 0);
        before = rejects(RejectReason.POSE_JUMP);
        h.run(0.1);
        assertTrue(rejects(RejectReason.POSE_JUMP) > before, "2 m away from the pose");

        h.camera.seen = () -> null;
        h.setMode(Mode.TELEOP);
        h.driver.setRightX(1.0);
        h.driver.notifyNewData();
        h.run(1.0);
        h.camera.seen = h::pose;
        before = rejects(RejectReason.ROTATING_TOO_FAST);
        h.run(0.2);
        assertTrue(rejects(RejectReason.ROTATING_TOO_FAST) > before, "spinning");
        assertFalse(h.robot.visionForTest().hasRecentFix(), "none of these frames counts as a fix");
    }
}
