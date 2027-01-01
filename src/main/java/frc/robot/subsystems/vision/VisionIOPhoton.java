package frc.robot.subsystems.vision;

import java.util.List;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;

import frc.robot.Constants.VisionConstants;

/**
 * PhotonVision implementation of {@link VisionIO}. Uses a multi-tag solve per
 * camera (falling back to the lowest-ambiguity single tag) and rejects
 * ambiguous / out-of-bounds estimates before reporting them.
 */
public class VisionIOPhoton implements VisionIO {

    private final PhotonCamera[] cameras;
    private final PhotonPoseEstimator[] estimators;

    public VisionIOPhoton() {
        this(VisionConstants.PHOTON_CAMERA_NAMES, VisionConstants.PHOTON_ROBOT_TO_CAMERAS);
    }

    VisionIOPhoton(String[] names, Transform3d[] mountings) {
        // A name without a mounting is left out, and not a crash at boot. The boot check names it.
        int n = Math.min(names.length, mountings.length);
        cameras = new PhotonCamera[n];
        estimators = new PhotonPoseEstimator[n];
        for (int i = 0; i < n; i++) {
            cameras[i] = new PhotonCamera(names[i]);
            estimators[i] = new PhotonPoseEstimator(VisionConstants.FIELD_LAYOUT, mountings[i]);
        }
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        int n = cameras.length;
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

        for (int i = 0; i < n; i++) {
            inputs.cameraConnected[i] = cameras[i].isConnected();

            List<PhotonPipelineResult> results = cameras[i].getAllUnreadResults();
            if (results.isEmpty()) {
                continue;
            }
            // Drain EVERY unread result (high-FPS cameras produce several per
            // robot loop) and keep the freshest VALID estimate. If none is valid,
            // the newest one goes to Vision, which rejects it by name.
            EstimatedRobotPose pose = null;
            boolean valid = false;
            for (PhotonPipelineResult result : results) {
                inputs.cameraSeesTarget[i] |= result.hasTargets();
                if (!result.hasTargets()) {
                    continue;
                }
                Optional<EstimatedRobotPose> estimate = estimators[i].estimateCoprocMultiTagPose(result);
                if (estimate.isEmpty()) {
                    estimate = estimators[i].estimateLowestAmbiguityPose(result);
                }
                if (estimate.isPresent() && (isValid(estimate.get()) || !valid)) {
                    pose = estimate.get();
                    valid = isValid(pose);
                }
            }
            if (pose == null) {
                continue;
            }
            inputs.hasObservation[i] = true;
            inputs.observationXMeters[i] = pose.estimatedPose.getX();
            inputs.observationYMeters[i] = pose.estimatedPose.getY();
            inputs.observationThetaRad[i] = pose.estimatedPose.toPose2d().getRotation().getRadians();
            inputs.observationTimestamp[i] = pose.timestampSeconds;
            inputs.observationTagCount[i] = pose.targetsUsed.size();
            inputs.observationAvgTagDist[i] = averageTagDistance(pose);
            inputs.observationAmbiguous[i] = isAmbiguous(pose);
            inputs.observationHeightMeters[i] = pose.estimatedPose.getZ();
        }
    }

    /** The live ambiguity ceiling; starts at the deployed constant. */
    private double maxAmbiguity = VisionConstants.MAX_POSE_AMBIGUITY;

    @Override
    public void setMaxPoseAmbiguity(double value) {
        maxAmbiguity = value;
    }

    private boolean isValid(EstimatedRobotPose estimate) {
        if (isAmbiguous(estimate)) {
            return false;
        }
        Pose3d pose = estimate.estimatedPose;
        double margin = 0.5;
        double length = VisionConstants.FIELD_LAYOUT.getFieldLength();
        double width = VisionConstants.FIELD_LAYOUT.getFieldWidth();
        // The Z check catches bad solves the 2D bounds cannot: a robot pose a
        // meter underground or in the air is always a bad tag solution.
        return pose.getX() >= -margin && pose.getX() <= length + margin
            && pose.getY() >= -margin && pose.getY() <= width + margin
            && Math.abs(pose.getZ()) <= VisionConstants.MAX_POSE_HEIGHT_METERS;
    }

    private boolean isAmbiguous(EstimatedRobotPose estimate) {
        List<PhotonTrackedTarget> targets = estimate.targetsUsed;
        return targets.size() == 1 && targets.get(0).getPoseAmbiguity() > maxAmbiguity;
    }

    private double averageTagDistance(EstimatedRobotPose estimate) {
        double total = 0.0;
        int count = 0;
        for (PhotonTrackedTarget target : estimate.targetsUsed) {
            var tagPose = VisionConstants.FIELD_LAYOUT.getTagPose(target.getFiducialId());
            if (tagPose.isPresent()) {
                total += estimate.estimatedPose.getTranslation().getDistance(tagPose.get().getTranslation());
                count++;
            }
        }
        return count > 0 ? total / count : Double.MAX_VALUE;
    }
}
