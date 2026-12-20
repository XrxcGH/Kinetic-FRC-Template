package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * A tiny global snapshot of the robot's estimated pose + velocity, published by
 * the swerve drivetrain each loop.
 *
 * OPTIONAL convenience: code that only needs "where/how fast is the robot"
 * (an aiming calc, an LED, a logging helper) can read
 * {@code RobotState.getInstance().getPose()} instead of threading a Swerve
 * reference through everything. The template still passes Swerve directly where
 * it matters; this is here for the cases where a singleton read is cleaner.
 *
 * Thread-safe (the drivetrain's odometry may update from another thread).
 */
public class RobotState {

    private static RobotState instance;

    public static synchronized RobotState getInstance() {
        if (instance == null) {
            instance = new RobotState();
        }
        return instance;
    }

    private Pose2d pose = new Pose2d();
    private ChassisSpeeds robotRelativeSpeeds = new ChassisSpeeds();

    private RobotState() {}

    /** Called by the drivetrain each loop. */
    public synchronized void update(Pose2d pose, ChassisSpeeds robotRelativeSpeeds) {
        this.pose = pose;
        this.robotRelativeSpeeds = robotRelativeSpeeds;
    }

    public synchronized Pose2d getPose() { return pose; }
    public synchronized Rotation2d getRotation() { return pose.getRotation(); }
    public synchronized ChassisSpeeds getRobotRelativeSpeeds() { return robotRelativeSpeeds; }
}
