package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.util.AimingCalculator;

/**
 * Pins the two ways a shot can be impossible while every other signal says it is
 * ready, because both fail SILENTLY without these flags and both throw a game
 * piece away when they do.
 *
 * The turret trims an out-of-travel aim angle to its limit, and then measures
 * "am I on target" against the trimmed number, so it reports success while
 * pointing somewhere else. The lookup tables hand back their end row for any
 * distance past the last one that was measured, with no complaint, so a long shot
 * gets a speed meant for a much shorter one. In both cases the mechanism
 * converges perfectly on a command that misses.
 *
 * If someone later deletes {@code isTargetClamped()} or {@code withinTableRange}
 * because "nothing uses it", this fails and says why.
 */
class ShotRefusalTest {

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void teardown() {
        HAL.shutdown();
    }

    /** Tables that only cover 2 m to 5 m, so the edges are easy to step over. */
    private static AimingCalculator narrowTableCalculator() {
        double[][] speeds = {{2.0, 30.0}, {5.0, 45.0}};
        double[][] angles = {{2.0, 55.0}, {5.0, 44.0}};
        double[][] flight = {{2.0, 0.6}, {5.0, 1.0}};
        return new AimingCalculator(speeds, angles, flight, 0.0, 0.0, 0.5, 0.0);
    }

    private static AimingCalculator.ShotParameters shotAtDistance(double meters) {
        return narrowTableCalculator().solve(
            new Pose2d(0, 0, Rotation2d.kZero),
            new ChassisSpeeds(0, 0, 0),
            new Translation2d(),
            new Translation3d(meters, 0.0, 2.0));
    }

    @Test
    void distanceInsideTheTablesIsAcceptable() {
        assertTrue(shotAtDistance(3.5).withinTableRange(),
            "3.5 m is between the 2 m and 5 m rows, so the interpolation is real data");
    }

    @Test
    void distancePastTheLastRowIsRefused() {
        var shot = shotAtDistance(9.0);
        assertFalse(shot.withinTableRange(),
            "9 m is past the 5 m row: the table cannot answer, and the gate must not fire");
        // The point of the flag: the numbers still LOOK fine, which is exactly why
        // a flag is needed instead of trusting the value.
        assertTrue(shot.flywheelRps() > 0, "the clamped lookup still returns the end row");
    }

    @Test
    void distanceShortOfTheFirstRowIsRefused() {
        assertFalse(shotAtDistance(0.5).withinTableRange(),
            "0.5 m is short of the 2 m row, so the speed would be the 2 m speed");
    }

    @Test
    void turretReportsWhenAnAimAngleWasTrimmedToItsLimit() {
        Turret turret = new Turret(new TurretIO() {});

        turret.setAngle(0.0);
        assertFalse(turret.isTargetClamped(), "straight ahead is inside every sane travel limit");

        // Well outside any travel a turret could have.
        turret.setAngle(Constants.TurretConstants.MAX_ANGLE + 45.0);
        assertTrue(turret.isTargetClamped(),
            "an unreachable aim angle must be reported, not silently trimmed and called on target");
    }
}
