package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import frc.robot.util.AimingCalculator;

/**
 * Pure-math checks on the shoot-on-the-move solver, pinning the physics fixed in
 * review: the projectile is BALLISTIC after release, so the aim lead must be
 * (release velocity x flight time) - robot acceleration must never be integrated
 * over the whole flight (the old {@code 1/2*a*t^2} bug over-led by meters).
 *
 * Uses a launcher at robot center with constant 1 s flight time so the expected
 * lead is exactly the release velocity, independent of the distance iteration.
 */
class AimingCalculatorTest {

    private static final double FLIGHT_TIME_SEC = 1.0;

    /** Tables: constant flight time; flywheel/angle values are irrelevant here. */
    private static AimingCalculator centeredCalculator() {
        double[][] flat = {{0.0, 10.0}, {20.0, 10.0}};
        double[][] flight = {{0.0, FLIGHT_TIME_SEC}, {20.0, FLIGHT_TIME_SEC}};
        return new AimingCalculator(flat, flat, flight, 0.0, 0.0, 0.5, 0.05);
    }

    @Test
    void stationaryShotAimsStraightAtTarget() {
        var shot = centeredCalculator().solve(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(0, 0, 0),
            new Translation2d(),
            new Translation3d(5.0, 0.0, 2.0));
        assertEquals(0.0, shot.turretAngleDeg(), 1e-9, "no motion -> no lead");
        assertEquals(5.0, shot.distanceMeters(), 1e-9);
    }

    @Test
    void movingShotLeadsByVelocityTimesFlightTime() {
        // Robot slides +Y at 2 m/s; target 5 m ahead (+X). With t = 1 s the aim
        // point must shift to (5, -2): lead angle = atan2(-2, 5).
        var shot = centeredCalculator().solve(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(0, 2.0, 0),
            new Translation2d(),
            new Translation3d(5.0, 0.0, 2.0));
        assertEquals(Math.toDegrees(Math.atan2(-2.0, 5.0)), shot.turretAngleDeg(), 1e-6);
    }

    @Test
    void accelerationIsNotIntegratedOverFlightTime() {
        // Zero velocity, hard 4 m/s^2 sideways acceleration. The old 1/2*a*t^2 bug
        // would lead by 2 m; the correct lead is only a * RELEASE_LATENCY * t,
        // a few centimeters. Assert the aim point moved well under 0.5 m.
        var shot = centeredCalculator().solve(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(0, 0, 0),
            new Translation2d(0, 4.0),
            new Translation3d(5.0, 0.0, 2.0));
        double leadMeters = Math.abs(Math.tan(Math.toRadians(shot.turretAngleDeg()))) * 5.0;
        assertTrue(leadMeters < 0.5,
            "acceleration must only project release velocity over a short latency, got lead of "
                + leadMeters + " m");
    }
}
