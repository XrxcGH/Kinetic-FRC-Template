package frc.robot.util;

import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/**
 * Alliance-aware coordinate flipping. Define field positions (scoring spots, the
 * shooter target, auto-align poses, ...) for the BLUE alliance, then wrap them in
 * {@code AllianceFlipUtil.apply(...)} to get the correct coordinates on RED.
 *
 * It defers to PathPlanner's {@link FlippingUtil}, whose {@code symmetryType}
 * STATIC FIELD (defaulted per-game by the PathPlannerLib version, NOT read from
 * the GUI's settings.json) decides mirrored-vs-rotational symmetry - so this
 * flips exactly the same way your autonomous paths do. If your game's symmetry
 * ever disagrees, set {@code FlippingUtil.symmetryType} once at boot in Robot.
 *
 * Example (in {@link frc.robot.Superstructure}):
 * <pre>Translation3d target = AllianceFlipUtil.apply(ShooterConstants.TARGET_POSITION);</pre>
 */
public final class AllianceFlipUtil {
    private AllianceFlipUtil() {}

    // Latched: once the DS has reported an alliance, keep it through transient
    // DS drops instead of silently snapping back to the Blue default mid-match.
    private static Alliance lastKnownAlliance = null;

    /** True when we should flip to the red-alliance frame. */
    public static boolean shouldFlip() {
        DriverStation.getAlliance().ifPresent(alliance -> lastKnownAlliance = alliance);
        return lastKnownAlliance == Alliance.Red;
    }

    /** False until the DS has reported an alliance at least once. While false,
     *  everything alliance-relative silently assumes BLUE - surface it (Dashboard
     *  raises an alert when enabled without a known alliance). */
    public static boolean isAllianceKnown() {
        DriverStation.getAlliance().ifPresent(alliance -> lastKnownAlliance = alliance);
        return lastKnownAlliance != null;
    }

    public static Translation2d apply(Translation2d translation) {
        return shouldFlip() ? FlippingUtil.flipFieldPosition(translation) : translation;
    }

    public static Rotation2d apply(Rotation2d rotation) {
        return shouldFlip() ? FlippingUtil.flipFieldRotation(rotation) : rotation;
    }

    public static Pose2d apply(Pose2d pose) {
        return shouldFlip() ? FlippingUtil.flipFieldPose(pose) : pose;
    }

    /** Flips the X/Y of a 3D field point, keeping the height (Z) unchanged. */
    public static Translation3d apply(Translation3d translation) {
        if (!shouldFlip()) {
            return translation;
        }
        Translation2d flipped = FlippingUtil.flipFieldPosition(
            new Translation2d(translation.getX(), translation.getY()));
        return new Translation3d(flipped.getX(), flipped.getY(), translation.getZ());
    }
}
