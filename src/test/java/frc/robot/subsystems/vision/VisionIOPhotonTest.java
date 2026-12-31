package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Collections;
import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.common.networktables.NTTopicSet;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.NetworkTableInstance;

import frc.robot.Constants.VisionConstants;

/**
 * What the first PhotonVision camera sees ends up in the right input. The results are made
 * here and sent the way a coprocessor sends them, so no camera and no tag detection is tested.
 */
class VisionIOPhotonTest {

    private static final Pose3d ROBOT = new Pose3d(3.0, 5.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(40.0)));

    /** Not the team's own: its lists may be empty. */
    private static final Transform3d MOUNTING =
        new Transform3d(new Translation3d(0.3, 0.0, 0.2), new Rotation3d(0.0, Math.toRadians(-15), 0.0));

    private static NTTopicSet topics;
    private static VisionIOPhoton io;
    private static long sequence = 0;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        io = new VisionIOPhoton(new String[] {"test"}, new Transform3d[] {MOUNTING});
        topics = new NTTopicSet();
        topics.subTable = NetworkTableInstance.getDefault().getTable("photonvision").getSubTable("test");
        topics.updateEntries();
    }

    private static Pose3d camera() { return ROBOT.transformBy(MOUNTING); }

    private static PhotonTrackedTarget tag(int id, double ambiguity) {
        Transform3d seen = new Transform3d(camera(), VisionConstants.FIELD_LAYOUT.getTagPose(id).orElseThrow());
        return new PhotonTrackedTarget(0, 0, 1, 0, id, -1, -1, seen, seen, ambiguity,
            Collections.nCopies(4, new TargetCorner(0, 0)), List.of());
    }

    private static VisionIO.VisionIOInputs read(List<PhotonTrackedTarget> tags, Optional<MultiTargetPNPResult> multi) {
        sequence++;
        topics.resultPublisher.set(
            new PhotonPipelineResult(sequence, sequence * 20_000, sequence * 20_000 + 5_000, 0, tags, multi), 1024);
        VisionIO.VisionIOInputs in = new VisionIO.VisionIOInputs();
        io.updateInputs(in);
        return in;
    }

    private static void assertSeesTheRobot(VisionIO.VisionIOInputs in, int tags) {
        assertTrue(in.cameraSeesTarget[0]);
        assertTrue(in.hasObservation[0]);
        assertEquals(ROBOT.getX(), in.observationXMeters[0], 1e-3);
        assertEquals(ROBOT.getY(), in.observationYMeters[0], 1e-3);
        assertEquals(Math.toRadians(40.0), in.observationThetaRad[0], 1e-3);
        assertEquals(0.0, in.observationHeightMeters[0], 1e-3);
        assertEquals(tags, in.observationTagCount[0]);
    }

    @Test
    void oneTag() {
        int id = VisionConstants.FIELD_LAYOUT.getTags().get(0).ID;
        VisionIO.VisionIOInputs in = read(List.of(tag(id, 0.0)), Optional.empty());
        assertSeesTheRobot(in, 1);
        assertFalse(in.observationAmbiguous[0]);
        assertEquals(VisionConstants.FIELD_LAYOUT.getTagPose(id).orElseThrow().getTranslation()
            .getDistance(ROBOT.getTranslation()), in.observationAvgTagDist[0], 1e-3);

        in = read(List.of(tag(id, VisionConstants.MAX_POSE_AMBIGUITY + 0.01)), Optional.empty());
        assertTrue(in.hasObservation[0], "Vision rejects it, and counts it by name");
        assertTrue(in.observationAmbiguous[0]);
    }

    @Test
    void twoTagsAreNeverAmbiguous() {
        int first = VisionConstants.FIELD_LAYOUT.getTags().get(0).ID;
        int second = VisionConstants.FIELD_LAYOUT.getTags().get(1).ID;
        var solved = new MultiTargetPNPResult(new PnpResult(new Transform3d(Pose3d.kZero, camera()), 0.1),
            List.of((short) first, (short) second));
        VisionIO.VisionIOInputs in = read(List.of(tag(first, VisionConstants.MAX_POSE_AMBIGUITY + 0.01), tag(second, VisionConstants.MAX_POSE_AMBIGUITY + 0.01)), Optional.of(solved));
        assertSeesTheRobot(in, 2);
        assertFalse(in.observationAmbiguous[0]);
    }

    /** Without this, the robot code stops at boot with an index error. */
    @Test
    void aCameraWithoutAMountingIsLeftOut() {
        VisionIO.VisionIOInputs in = new VisionIO.VisionIOInputs();
        new VisionIOPhoton(new String[] {"left", "right"}, new Transform3d[] {new Transform3d()}).updateInputs(in);
        assertEquals(1, in.cameraConnected.length);
    }

    @Test
    void noTagIsNoObservation() {
        VisionIO.VisionIOInputs in = read(List.of(), Optional.empty());
        assertFalse(in.cameraSeesTarget[0]);
        assertFalse(in.hasObservation[0]);
    }
}
