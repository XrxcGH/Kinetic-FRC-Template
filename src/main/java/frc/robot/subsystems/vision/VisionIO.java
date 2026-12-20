package frc.robot.subsystems.vision;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware-abstraction layer for the {@link Vision} subsystem.
 *
 * Each loop the IO produces up to one accepted pose observation PER CAMERA (the
 * backend does its own validity filtering). Because the observations are logged
 * as {@link VisionIOInputs}, the pose-fusion decisions replay deterministically.
 * The arrays are parallel and sized to the number of cameras.
 *
 * REAL/SIM use {@link VisionIOLimelight} or {@link VisionIOPhoton} (chosen by
 * {@link frc.robot.Constants.VisionConstants#BACKEND}); REPLAY uses a no-op.
 */
public interface VisionIO {

    @AutoLog
    class VisionIOInputs {
        public boolean[] cameraConnected = new boolean[0];  // camera link is up
        public boolean[] cameraSeesTarget = new boolean[0]; // camera currently sees >=1 tag
        public boolean[] hasObservation = new boolean[0];
        public double[] observationXMeters = new double[0];
        public double[] observationYMeters = new double[0];
        public double[] observationThetaRad = new double[0];
        public double[] observationTimestamp = new double[0]; // FPGA seconds
        public int[] observationTagCount = new int[0];
        public double[] observationAvgTagDist = new double[0]; // meters
    }

    default void updateInputs(VisionIOInputs inputs) {}

    /**
     * Re-apply the single-tag ambiguity ceiling live. It lives in the IO because
     * that is where each backend can see its own per-tag ambiguity number, and it
     * is a threshold rather than a description of the robot, so it is tunable
     * like every other vision gate. Consumed by the {@code LoggedTunableNumber}
     * wiring in {@link Vision}.
     */
    default void setMaxPoseAmbiguity(double maxAmbiguity) {}
}
