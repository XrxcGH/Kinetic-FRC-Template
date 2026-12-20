package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Generic "shoot on the move" aiming solver.
 *
 * Given the robot's pose, its field-relative velocity AND acceleration, and a 3D
 * target position, this returns the turret angle, flywheel speed, and launch
 * angle needed to hit the target - compensating for how far the robot (and the
 * projectile's aim point) will move during the ball's flight time.
 *
 * How it works:
 *  1. Compute the launch point in field coordinates from the robot pose + the
 *     launch offset (the launcher is usually not at robot center, so chassis
 *     ROTATION also adds a velocity there).
 *  2. Iteratively solve for a "virtual target": the point to aim at now so that,
 *     after the ball's flight time, the ball and the real target coincide. Each
 *     iteration looks up flight time for the current estimated distance and
 *     shifts the aim point back by (release velocity x flight time). The ball is
 *     BALLISTIC after release, so robot acceleration is used only to project the
 *     release velocity a short latency ahead - never over the whole flight.
 *  3. From the converged virtual target, read the horizontal distance and look
 *     up flywheel speed + launch angle, and compute the turret angle (field
 *     bearing to the virtual target, converted to robot-relative).
 *
 * This class is GAME-AGNOSTIC: the target position and the lookup tables are
 * inputs. Populate the tables from test shots (they live in ShooterConstants).
 */
public class AimingCalculator {

    /** Result of a solve: everything a shooter+turret needs to take the shot. */
    public record ShotParameters(
        double turretAngleDeg,   // robot-relative turret angle to aim
        double flywheelRps,      // flywheel surface speed (wheel rotations/sec)
        double launchAngleDeg,   // launch/hood angle (wire to a hood if you have one)
        double distanceMeters,   // horizontal distance to the (virtual) target
        // False when the distance fell outside the rows of the lookup tables, so
        // the numbers above are the nearest measured row rather than a real
        // answer. An InterpolatingDoubleTreeMap does not extrapolate: ask it
        // about 9 m when your longest test shot was 6 m and it hands back the 6 m
        // speed with no complaint, and the shot falls meters short. The shooting
        // gate reads this and refuses to fire rather than throwing a piece away.
        boolean withinTableRange) {}

    private static final int SOLVER_ITERATIONS = 5;

    private final InterpolatingDoubleTreeMap flywheelTable = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap launchAngleTable = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap flightTimeTable = new InterpolatingDoubleTreeMap();

    // The distance range all three tables actually cover, which is the narrowest
    // of the three - a distance one table can answer but another cannot is still
    // a guess.
    private final double minTableDistance;
    private final double maxTableDistance;

    private final double launchForwardOffset; // meters, +X (robot forward)
    private final double launchLeftOffset;    // meters, +Y (robot left)
    private final double launchHeight;        // meters, above the floor
    private final double releaseLatencySec;   // solve->release latency for accel projection

    /**
     * @param distanceToFlywheelRps  {distanceMeters, wheelRps} rows
     * @param distanceToLaunchAngle  {distanceMeters, launchAngleDeg} rows
     * @param distanceToFlightTime   {distanceMeters, flightTimeSeconds} rows
     * @param launchForwardOffset    launcher offset from robot center (+X fwd, m)
     * @param launchLeftOffset       launcher offset from robot center (+Y left, m)
     * @param launchHeight           launcher height above the floor (m)
     * @param releaseLatencySec      how far ahead (s) acceleration projects the
     *                               RELEASE velocity (solve->release latency);
     *                               0 disables acceleration entirely
     */
    public AimingCalculator(double[][] distanceToFlywheelRps, double[][] distanceToLaunchAngle,
            double[][] distanceToFlightTime, double launchForwardOffset, double launchLeftOffset,
            double launchHeight, double releaseLatencySec) {
        for (double[] row : distanceToFlywheelRps) flywheelTable.put(row[0], row[1]);
        for (double[] row : distanceToLaunchAngle) launchAngleTable.put(row[0], row[1]);
        for (double[] row : distanceToFlightTime) flightTimeTable.put(row[0], row[1]);
        minTableDistance = Math.max(firstColumnMin(distanceToFlywheelRps),
            Math.max(firstColumnMin(distanceToLaunchAngle), firstColumnMin(distanceToFlightTime)));
        maxTableDistance = Math.min(firstColumnMax(distanceToFlywheelRps),
            Math.min(firstColumnMax(distanceToLaunchAngle), firstColumnMax(distanceToFlightTime)));
        this.launchForwardOffset = launchForwardOffset;
        this.launchLeftOffset = launchLeftOffset;
        this.launchHeight = launchHeight;
        this.releaseLatencySec = releaseLatencySec;
    }

    private static double firstColumnMin(double[][] table) {
        double min = Double.POSITIVE_INFINITY;
        for (double[] row : table) min = Math.min(min, row[0]);
        return min;
    }

    private static double firstColumnMax(double[][] table) {
        double max = Double.NEGATIVE_INFINITY;
        for (double[] row : table) max = Math.max(max, row[0]);
        return max;
    }

    /** The launcher's field-coordinate position (X, Y, Z) for a robot pose. */
    private Translation3d launchPosition(Pose2d robotPose) {
        double heading = robotPose.getRotation().getRadians();
        double x = robotPose.getX() + launchForwardOffset * Math.cos(heading) - launchLeftOffset * Math.sin(heading);
        double y = robotPose.getY() + launchForwardOffset * Math.sin(heading) + launchLeftOffset * Math.cos(heading);
        return new Translation3d(x, y, launchHeight);
    }

    /**
     * Solves for the shot parameters that hit {@code target} while moving.
     *
     * @param robotPose            current field pose
     * @param fieldRelativeSpeeds  robot velocity in FIELD frame (vx, vy, omega)
     * @param fieldAccel           robot linear acceleration in the FIELD frame (m/s^2)
     * @param target               3D field position to hit
     */
    public ShotParameters solve(Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds,
            Translation2d fieldAccel, Translation3d target) {
        double heading = robotPose.getRotation().getRadians();
        Translation3d launch = launchPosition(robotPose);

        // Velocity of the LAUNCH POINT in the field frame. Because the launcher
        // is off-center, chassis rotation (omega) adds a tangential velocity.
        double omega = fieldRelativeSpeeds.omegaRadiansPerSecond;
        double launchVelX = fieldRelativeSpeeds.vxMetersPerSecond
            + (-launchForwardOffset * Math.sin(heading) - launchLeftOffset * Math.cos(heading)) * omega;
        double launchVelY = fieldRelativeSpeeds.vyMetersPerSecond
            + (launchForwardOffset * Math.cos(heading) - launchLeftOffset * Math.sin(heading)) * omega;

        // The projectile inherits the launch point's velocity AT RELEASE and is
        // ballistic afterward. Acceleration only refines the release-velocity
        // prediction over the short solve->release latency.
        double releaseVelX = launchVelX + fieldAccel.getX() * releaseLatencySec;
        double releaseVelY = launchVelY + fieldAccel.getY() * releaseLatencySec;

        // Iteratively refine the aim point (virtual target) for flight time.
        double virtualX = target.getX();
        double virtualY = target.getY();
        double horizontalDist = Math.hypot(virtualX - launch.getX(), virtualY - launch.getY());
        for (int i = 0; i < SOLVER_ITERATIONS; i++) {
            double t = flightTimeTable.get(horizontalDist);
            // Aim back by the inherited-velocity drift over the flight: v_release * t.
            virtualX = target.getX() - releaseVelX * t;
            virtualY = target.getY() - releaseVelY * t;
            horizontalDist = Math.hypot(virtualX - launch.getX(), virtualY - launch.getY());
        }

        double dx = virtualX - launch.getX();
        double dy = virtualY - launch.getY();
        double fieldBearingDeg = Math.toDegrees(Math.atan2(dy, dx));
        double turretAngleDeg = wrapDegrees(fieldBearingDeg - robotPose.getRotation().getDegrees());

        double flywheelRps = flywheelTable.get(horizontalDist);
        double launchAngleDeg = launchAngleTable.get(horizontalDist);
        boolean withinTableRange = horizontalDist >= minTableDistance && horizontalDist <= maxTableDistance;

        return new ShotParameters(turretAngleDeg, flywheelRps, launchAngleDeg, horizontalDist, withinTableRange);
    }

    /** Wraps an angle to [-180, 180). */
    private static double wrapDegrees(double degrees) {
        return ((degrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}
