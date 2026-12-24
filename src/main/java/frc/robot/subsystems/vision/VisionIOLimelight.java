package frc.robot.subsystems.vision;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.DriverStation;

import frc.robot.Constants.VisionConstants;
import frc.robot.LimelightHelpers;

/**
 * Limelight implementation of {@link VisionIO}. Sends the robot heading to each
 * Limelight, then reads back a fused pose estimate per camera.
 *
 * <p>While DISABLED (match setup) it reads <b>MegaTag1</b> - a full field solve,
 * including heading, straight from the tags - so the drive team sees the robot's
 * true pose before the gyro is aligned. While ENABLED it uses <b>MegaTag2</b>
 * (gyro-assisted), which is far more stable while driving.
 */
public class VisionIOLimelight implements VisionIO {

    private final String[] names = VisionConstants.LIMELIGHT_NAMES;
    private final DoubleSupplier headingDegrees;

    /** @param headingDegrees the robot's current yaw (deg), needed by MegaTag2. */
    public VisionIOLimelight(DoubleSupplier headingDegrees) {
        this.headingDegrees = headingDegrees;
        // Guarded, not assumed: an unpaired name (added without a matching
        // mounting row) must be a named error, not a boot crash-loop.
        boolean posesPaired = VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA.length == names.length;
        if (!posesPaired) {
            DriverStation.reportError(
                "[Vision] LIMELIGHT_NAMES has " + names.length + " entries but LIMELIGHT_ROBOT_TO_CAMERA has "
                    + VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA.length
                    + " - camera mountings NOT pushed; fix Constants.VisionConstants.", false);
        }
        for (int i = 0; i < names.length; i++) {
            String ll = "limelight-" + names[i];
            LimelightHelpers.setPipelineIndex(ll, VisionConstants.APRILTAG_PIPELINE);
            LimelightHelpers.setLEDMode_ForceOff(ll);
            // Push the robot-to-camera mounting FROM CODE so the number that is
            // reviewed and versioned is the number the camera solves with - not
            // whatever was last typed into the web UI.
            if (posesPaired) {
                double[] m = VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA[i];
                LimelightHelpers.setCameraPose_RobotSpace(ll, m[0], m[1], m[2], m[3], m[4], m[5]);
            }
        }
    }

    /** The live ambiguity ceiling; starts at the deployed constant. */
    private double maxAmbiguity = VisionConstants.MAX_POSE_AMBIGUITY;

    @Override
    public void setMaxPoseAmbiguity(double value) {
        maxAmbiguity = value;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        int n = names.length;
        inputs.cameraConnected = new boolean[n];
        inputs.cameraSeesTarget = new boolean[n];
        inputs.hasObservation = new boolean[n];
        inputs.observationXMeters = new double[n];
        inputs.observationYMeters = new double[n];
        inputs.observationThetaRad = new double[n];
        inputs.observationTimestamp = new double[n];
        inputs.observationTagCount = new int[n];
        inputs.observationAvgTagDist = new double[n];
        inputs.observationAmbiguous = new boolean[n];
        inputs.observationHeightMeters = new double[n];

        boolean disabled = DriverStation.isDisabled();
        double heading = headingDegrees.getAsDouble();
        for (int i = 0; i < n; i++) {
            String ll = "limelight-" + names[i];
            // Heartbeat increments per frame while the camera is alive; NT4 drops
            // the topic when the camera disconnects, so 0 means "not connected".
            inputs.cameraConnected[i] = LimelightHelpers.getHeartbeat(ll) > 0.0;
            inputs.cameraSeesTarget[i] = LimelightHelpers.getTV(ll);

            // ALWAYS seed the orientation, even while disabled (where MegaTag1
            // ignores it): the camera caches the last value it received, so a
            // disabled-time skip would leave the FIRST enabled MegaTag2 frames
            // solving against a stale/zero yaw - and they fuse at full trust.
            LimelightHelpers.SetRobotOrientation(ll, heading, 0, 0, 0, 0, 0);
            // Disabled: MegaTag1 (absolute pose+heading from tags). Enabled: MegaTag2.
            LimelightHelpers.PoseEstimate estimate = disabled
                ? LimelightHelpers.getBotPoseEstimate_wpiBlue(ll)
                : LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(ll);
            if (estimate == null || estimate.tagCount == 0) {
                continue;
            }
            // MegaTag1 single-tag solves can be AMBIGUOUS (two mirrored poses).
            // Since the disabled path trusts the vision heading, Vision rejects them -
            // including (conservatively) when no ambiguity data is available.
            inputs.observationAmbiguous[i] = disabled && estimate.tagCount == 1
                && (estimate.rawFiducials.length == 0
                    || estimate.rawFiducials[0].ambiguity > maxAmbiguity);
            inputs.hasObservation[i] = true;
            inputs.observationXMeters[i] = estimate.pose.getX();
            inputs.observationYMeters[i] = estimate.pose.getY();
            inputs.observationThetaRad[i] = estimate.pose.getRotation().getRadians();
            inputs.observationTimestamp[i] = estimate.timestampSeconds;
            inputs.observationTagCount[i] = estimate.tagCount;
            inputs.observationAvgTagDist[i] = estimate.avgTagDist;
        }
    }
}
