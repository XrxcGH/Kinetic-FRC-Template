package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.Constants.AutoConstants;
import frc.robot.subsystems.swerve.Swerve;

/**
 * Terminal drive-to-pose controller: a simple field-relative P controller that
 * closes the last few centimeters to an ABSOLUTE field pose. PathPlanner's
 * pathfinder gets the robot close; this finishes the job (pathfinding alone ends
 * wherever its coarse grid ends, which is not "scored").
 *
 * The target is a place on the field, for both alliances (the origin is always the blue
 * corner). Nothing flips it: see {@link AutoAlign} for what that means on red.
 */
public class DriveToPose extends Command {

    // Terminal-phase limits and tolerances. TUNE.
    private static final double MAX_SPEED_MPS = 1.5;
    private static final double MAX_OMEGA_RAD_PER_SEC = 2.0;
    private static final double POSITION_TOLERANCE_METERS = 0.03;
    private static final double ANGLE_TOLERANCE_RAD = Math.toRadians(2.0);
    // Hard stop: a robot stalled against a wall/defender just short of tolerance
    // must not hold the swerve requirement (and hang an auto) forever.
    private static final double TIMEOUT_SECONDS = 3.0;

    private final Swerve swerve;
    private final Pose2d target;
    private final edu.wpi.first.wpilibj.Timer timer = new edu.wpi.first.wpilibj.Timer();

    public DriveToPose(Swerve swerve, Pose2d target) {
        this.swerve = swerve;
        this.target = target;
        addRequirements(swerve);
    }

    @Override
    public void initialize() {
        timer.restart();
    }

    @Override
    public void execute() {
        Pose2d current = swerve.getPose();
        Translation2d error = target.getTranslation().minus(current.getTranslation());
        Rotation2d angleError = target.getRotation().minus(current.getRotation());

        double vx = MathUtil.clamp(error.getX() * AutoConstants.TRANSLATION_kP, -MAX_SPEED_MPS, MAX_SPEED_MPS);
        double vy = MathUtil.clamp(error.getY() * AutoConstants.TRANSLATION_kP, -MAX_SPEED_MPS, MAX_SPEED_MPS);
        double omega = MathUtil.clamp(angleError.getRadians() * AutoConstants.ROTATION_kP,
            -MAX_OMEGA_RAD_PER_SEC, MAX_OMEGA_RAD_PER_SEC);

        swerve.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(
            new ChassisSpeeds(vx, vy, omega), current.getRotation()));
    }

    @Override
    public boolean isFinished() {
        if (timer.hasElapsed(TIMEOUT_SECONDS)) {
            return true;
        }
        Pose2d current = swerve.getPose();
        return current.getTranslation().getDistance(target.getTranslation()) <= POSITION_TOLERANCE_METERS
            && Math.abs(target.getRotation().minus(current.getRotation()).getRadians()) <= ANGLE_TOLERANCE_RAD;
    }

    @Override
    public void end(boolean interrupted) {
        swerve.stop();
    }
}
