package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * Floating-point "close enough" comparisons. Never compare doubles (or poses
 * built from them) with {@code ==} - accumulated error makes exact equality
 * unreliable. Use {@link #epsilonEquals} with a tolerance instead.
 */
public final class EqualsUtil {
    private EqualsUtil() {}

    public static final double DEFAULT_EPSILON = 1e-9;

    public static boolean epsilonEquals(double a, double b, double epsilon) {
        return Math.abs(a - b) <= epsilon;
    }

    public static boolean epsilonEquals(double a, double b) {
        return epsilonEquals(a, b, DEFAULT_EPSILON);
    }

    /** True when two poses match within {@code epsilon} (meters and radians).
     *  The heading is compared through Rotation2d.minus so it wraps correctly -
     *  raw radians would call +179.9 deg and -179.9 deg "different". */
    public static boolean epsilonEquals(Pose2d a, Pose2d b, double epsilon) {
        return epsilonEquals(a.getX(), b.getX(), epsilon)
            && epsilonEquals(a.getY(), b.getY(), epsilon)
            && Math.abs(a.getRotation().minus(b.getRotation()).getRadians()) <= epsilon;
    }
}
