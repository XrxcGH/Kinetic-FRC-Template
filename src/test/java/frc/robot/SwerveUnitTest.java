package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.swerve.Module;
import frc.robot.subsystems.swerve.ModuleIO;

/**
 * Pure unit checks on the swerve constants and Module, pinning two review fixes:
 *
 * 1. GAIN UNITS: the swerve gains are declared in VOLTS per WHEEL RADIAN(/s) and
 *    each IO converts (Kraken x2*PI to wheel rotations, NEO /12 V to duty cycle).
 *    DRIVE_kV must therefore satisfy kV ~= 12 V / (max speed / wheel radius) -
 *    the original bug shipped the ROTOR-referenced Tuner X value (~5.4x small),
 *    making the robot drive at a fraction of commanded speed.
 *
 * 2. SETPOINT LOGGING: Module.runSetpoint must NOT mutate the caller's state
 *    (SwerveModuleState.optimize mutates in place) - Swerve logs the original
 *    and optimized setpoints separately, which is meaningless if they alias.
 */
class SwerveUnitTest {

    @Test
    void driveKvMatchesMaxSpeedInWheelRadianUnits() {
        double maxWheelRadPerSec = SwerveConstants.MAX_LINEAR_SPEED_MPS / SwerveConstants.WHEEL_RADIUS_METERS;
        double expectedKv = 12.0 / maxWheelRadPerSec;
        assertEquals(expectedKv, SwerveConstants.DRIVE_kV, expectedKv * 0.15,
            "DRIVE_kV must be in V per WHEEL rad/s (~12V at free speed); a rotor-referenced"
                + " value here makes the robot drive at a fraction of commanded speed");
    }

    @Test
    void wheelForceFeedforwardConvertsThroughTheMotorModel() {
        double[] capturedFfVolts = new double[1];
        Module module = new Module(new ModuleIO() {
            @Override
            public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
                capturedFfVolts[0] = feedforwardVolts;
            }
        }, 0);

        // 100 N straight along the wheel (both at 0 deg): force -> wheel torque
        // -> motor torque -> amps -> volts, using the configured motor's model.
        module.runSetpoint(new SwerveModuleState(1.0, Rotation2d.kZero), new Translation2d(100.0, 0.0));

        DCMotor model = SwerveConstants.MODULE_MOTOR == SwerveConstants.ModuleMotor.KRAKEN
            ? DCMotor.getKrakenX60(1) : DCMotor.getNEO(1);
        double expected = 100.0 * SwerveConstants.WHEEL_RADIUS_METERS
            / SwerveConstants.DRIVE_GEAR_RATIO / model.KtNMPerAmp * model.rOhms;
        assertEquals(expected, capturedFfVolts[0], 1e-9,
            "wheel-force FF must convert through the configured drive motor's kT and R");
    }

    @Test
    void runSetpointDoesNotMutateTheCallersState() {
        Module module = new Module(new ModuleIO() {}, 0); // inputs default: wheel at 0 deg
        // 180 deg setpoint: optimization flips it to 0 deg with negated speed, so
        // mutation of the input would be blatant.
        SwerveModuleState original = new SwerveModuleState(2.0, Rotation2d.fromDegrees(180));
        SwerveModuleState optimized = module.runSetpoint(original);

        assertNotSame(original, optimized, "runSetpoint must return a copy");
        assertEquals(2.0, original.speedMetersPerSecond, 1e-9, "caller's speed must be untouched");
        assertEquals(180.0, original.angle.getDegrees(), 1e-9, "caller's angle must be untouched");
        assertEquals(0.0, optimized.angle.getDegrees(), 1e-9, "flipped angle expected");
        assertEquals(-2.0, optimized.speedMetersPerSecond, 1e-9, "negated, cosine-scaled speed expected");
    }
}
