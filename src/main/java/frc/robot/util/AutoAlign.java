package frc.robot.util;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * Generic auto-alignment: pathfind the robot to any field {@link Pose2d} using
 * PathPlanner's pathfinder (which routes around field obstacles from the
 * navgrid) plus the same tuned holonomic controller as the autos.
 *
 * This is GAME-AGNOSTIC - you pass the target pose. Compute that pose from your
 * odometry + the AprilTag field layout for a scoring/pickup location, e.g.:
 * <pre>
 *   Pose2d tag = Constants.VisionConstants.FIELD_LAYOUT.getTagPose(id).get().toPose2d();
 *   swerve-drives-to: AutoAlign.toPose(tag.plus(scoringOffset));
 * </pre>
 *
 * Returns a Command (this is a PathPlanner tool, one of the two command-based
 * exceptions in this state-based project). Requires
 * {@code Pathfinding.setPathfinder(new LocalADStarAK())} at startup (done in Robot)
 * and a configured AutoBuilder (done in Swerve).
 */
public final class AutoAlign {
    private AutoAlign() {}

    /** Default travel limits while auto-aligning. TUNE for your robot. */
    public static final PathConstraints DEFAULT_CONSTRAINTS = new PathConstraints(
        3.0, 3.0, Units.degreesToRadians(540), Units.degreesToRadians(720));

    /** A command that pathfinds NEAR {@code target}, then closes the last few
     *  centimeters with a terminal {@link DriveToPose} controller (pathfinding
     *  alone stops wherever its coarse grid ends - not "scored"). */
    public static Command toPose(frc.robot.subsystems.swerve.Swerve swerve, Pose2d target) {
        return toPose(swerve, target, DEFAULT_CONSTRAINTS);
    }

    public static Command toPose(frc.robot.subsystems.swerve.Swerve swerve, Pose2d target,
            PathConstraints constraints) {
        return AutoBuilder.pathfindToPose(target, constraints)
            .andThen(new DriveToPose(swerve, target));
    }
}
