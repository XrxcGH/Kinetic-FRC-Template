// Based on Team 6328's robot code: Copyright (c) 2025 FRC 6328.
// http://github.com/Mechanical-Advantage
// MIT license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;

/**
 * Small geometry helpers for the conversions WPILib doesn't give you directly -
 * turning a {@link Pose2d} into a {@link Transform2d} and back, wrapping a bare
 * translation/rotation as a transform, and scaling a {@link Twist2d}. Handy when
 * composing offsets (e.g. a scoring pose = tag pose + a robot-relative transform).
 */
public final class GeomUtil {
    private GeomUtil() {}

    /** A transform that moves the origin to {@code pose}. */
    public static Transform2d toTransform2d(Pose2d pose) {
        return new Transform2d(pose.getTranslation(), pose.getRotation());
    }

    public static Transform2d toTransform2d(Translation2d translation) {
        return new Transform2d(translation, Rotation2d.kZero);
    }

    public static Transform2d toTransform2d(Rotation2d rotation) {
        return new Transform2d(Translation2d.kZero, rotation);
    }

    /** The pose you reach by applying {@code transform} from the field origin. */
    public static Pose2d toPose2d(Transform2d transform) {
        return new Pose2d(transform.getTranslation(), transform.getRotation());
    }

    public static Pose2d toPose2d(Translation2d translation) {
        return new Pose2d(translation, Rotation2d.kZero);
    }

    /** Scales all three components of a twist by {@code factor}. */
    public static Twist2d multiply(Twist2d twist, double factor) {
        return new Twist2d(twist.dx * factor, twist.dy * factor, twist.dtheta * factor);
    }

    /** The straight-line distance between two poses' translations (meters). */
    public static double distance(Pose2d a, Pose2d b) {
        return a.getTranslation().getDistance(b.getTranslation());
    }
}
