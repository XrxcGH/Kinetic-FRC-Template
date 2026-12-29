package frc.robot.util;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.Constants.VisionConstants;
import frc.robot.auto.PathJoins;
import frc.robot.subsystems.swerve.Swerve;

/**
 * Generic auto-alignment: pathfind the robot to any field {@link Pose2d} using
 * PathPlanner's pathfinder (which routes around field obstacles from the
 * navgrid) plus the same tuned holonomic controller as the autos.
 *
 * This is GAME-AGNOSTIC - you pass the target pose. Compute that pose from the
 * AprilTag field layout for a scoring or pickup location, for example 0.6 m in front of
 * a tag, with the front of the robot toward it:
 * <pre>
 *   Pose2d tag = Constants.VisionConstants.FIELD_LAYOUT.getTagPose(id).get().toPose2d();
 *   Transform2d inFront = new Transform2d(0.6, 0.0, Rotation2d.k180deg);
 *   Command align = AutoAlign.toPose(swerve, tag.plus(inFront));
 * </pre>
 *
 * The target is used as it is, on both alliances. The pose of a tag is right as it
 * stands. A pose that you wrote down for the blue side must go through
 * {@link AllianceFlipUtil#apply} first, or a red robot drives to the blue side.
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

    // Standing still this long means that the pathfinder has no path.
    private static final double NO_PATH_SECONDS = 2.0;
    private static final double NEAR_METERS = 1.0;

    /** A command that pathfinds NEAR {@code target}, then closes the last few
     *  centimeters with a terminal {@link DriveToPose} controller (pathfinding
     *  alone stops wherever its coarse grid ends - not "scored"). */
    public static Command toPose(Swerve swerve, Pose2d target) {
        return toPose(swerve, target, DEFAULT_CONSTRAINTS);
    }

    public static Command toPose(Swerve swerve, Pose2d target,
            PathConstraints constraints) {
        double length = VisionConstants.FIELD_LAYOUT.getFieldLength();
        double width = VisionConstants.FIELD_LAYOUT.getFieldWidth();
        if (!(target.getX() > 0 && target.getX() < length && target.getY() > 0 && target.getY() < width)) {
            return say("the target " + target + " is outside the field");
        }
        Timer standing = new Timer();
        Command wait = Commands.startRun(standing::restart, () -> {
            ChassisSpeeds speeds = swerve.getRobotRelativeSpeeds();
            if (Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > 0.05
                    || Math.abs(speeds.omegaRadiansPerSecond) > 0.05) {
                standing.restart();
            }
        }).until(() -> standing.hasElapsed(NO_PATH_SECONDS));
        // Only the last part ignores obstacles, so it is only for a target that is near.
        return AutoBuilder.pathfindToPose(target, constraints).raceWith(wait)
            .andThen(Commands.either(
                new DriveToPose(swerve, target),
                say(whyNoPath(target, Swerve.pathPlannerConfig().moduleConfig)),
                () -> swerve.getPose().getTranslation().getDistance(target.getTranslation()) < NEAR_METERS));
    }

    static String whyNoPath(Pose2d target, ModuleConfig module) {
        String noForce = PathJoins.noForce(module);
        return noForce.isEmpty() ? "no path to " + target + " was found, or something blocks the way" : noForce;
    }

    /** Ends at once, so an auto goes on with its next step. */
    private static Command say(String problem) {
        return Commands.runOnce(() ->
            DriverStation.reportError("[AutoAlign] The robot does not drive: " + problem + ".", false));
    }
}
