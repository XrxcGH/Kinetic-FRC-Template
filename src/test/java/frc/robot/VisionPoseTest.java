package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;

import frc.robot.RobotHarness.Mode;
import frc.robot.auto.AutoComposer;
import frc.robot.subsystems.vision.Vision.RejectReason;

/**
 * What the robot believes about where it is. One visible tag used to leave the
 * pose meters wrong, and autonomous then drove off at full speed.
 *
 * <p>The auto used here, "Test - Straight 3m", goes from (2, 4) to (5, 4).
 */
class VisionPoseTest {

    private static final String AUTO = "Test - Straight 3m";
    private static final Pose2d START = RobotHarness.at(2, 4, 0);

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }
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
        h.compose("path: Example Path");
        for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
            for (String auto : new String[] {"Choreo: Demo", AutoComposer.OPTION_NAME, AUTO}) {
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
        assertEquals("", RobotContainer.autoFileProblem("Choreo: Demo"));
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
        h.select(AUTO);
        h.setMode(Mode.AUTO); // no tag yet, so the start of the path is assumed
        h.run(0.5);
        assertTrue(h.speed() > 0.5);
        h.camera.seen = () -> new Pose2d(h.pose().getX() + 3.0, 6.5, h.pose().getRotation());
        h.run(1.0);
        assertEquals(0.0, h.speed(), 0.05);
        assertTrue(h.pose().getX() < 4.0, "it stopped on the way, and the pose did not snap: " + h.pose());
        assertEquals(4.0, h.pose().getY(), 0.2);
    }

    @Test
    void badFramesAreRejectedByName() {
        h.robot.swerve.resetPose(START);
        h.camera.seen = () -> START;
        h.camera.tagDistance = 20.0;
        int before = rejects(RejectReason.TOO_FAR);
        h.run(0.1);
        h.camera.tagDistance = 2.5;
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
