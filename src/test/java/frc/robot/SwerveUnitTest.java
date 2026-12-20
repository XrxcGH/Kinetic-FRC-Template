package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;

import org.junit.jupiter.api.Test;

import com.pathplanner.lib.config.RobotConfig;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.swerve.Module;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.Swerve;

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
        double maxWheelRadPerSec = Resolved.Swerve.maxLinearSpeedMps() / Resolved.Swerve.wheelRadiusMeters();
        double expectedKv = 12.0 / maxWheelRadPerSec;
        assertEquals(expectedKv, Resolved.Swerve.driveKv(), expectedKv * 0.15,
            "DRIVE_kV must be in V per WHEEL rad/s (~12V at free speed); a rotor-referenced"
                + " value here makes the robot drive at a fraction of commanded speed");
    }

    /**
     * PathPlanner's model of the robot is built in code from the resolved
     * hardware, not read from settings.json, so it is checked against the same
     * derived values the robot drives on: a drift here is a path follower
     * planning for a different robot.
     */
    @Test
    void thePathPlannerConfigIsTheDerivedRobot() {
        RobotConfig config = Swerve.pathPlannerConfig();
        assertEquals(SwerveConstants.ROBOT_MASS_KG, config.massKG, 1e-9);
        assertEquals(Resolved.Swerve.robotMoi(), config.MOI, 1e-9);
        assertEquals(Resolved.Swerve.wheelRadiusMeters(), config.moduleConfig.wheelRadiusMeters, 1e-9);
        assertEquals(Resolved.Swerve.maxLinearSpeedMps(), config.moduleConfig.maxDriveVelocityMPS, 1e-9);
        assertEquals(SwerveConstants.WHEEL_COF, config.moduleConfig.wheelCOF, 1e-9);
        assertEquals(Resolved.Swerve.driveCurrentLimit(), config.moduleConfig.driveCurrentLimit, 1e-9);
        // The drive motor is geared to the wheel: its free speed is the wheel's.
        DCMotor wheel = Resolved.Swerve.driveDcMotor(1).withReduction(Resolved.Swerve.driveGearRatio());
        assertEquals(wheel.freeSpeedRadPerSec, config.moduleConfig.driveMotor.freeSpeedRadPerSec, 1e-9);
        assertEquals(Resolved.Swerve.theoreticalMaxSpeedMps(),
            config.moduleConfig.driveMotor.freeSpeedRadPerSec * Resolved.Swerve.wheelRadiusMeters(), 1e-9,
            "the geared motor's free speed at the wheel is the derived top speed");
        assertEquals(4, config.numModules);
        for (int i = 0; i < 4; i++) {
            assertEquals(SwerveConstants.MODULE_TRANSLATIONS[i], config.moduleLocations[i]);
        }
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

        DCMotor model = Resolved.Swerve.driveDcMotor(1);
        double expected = 100.0 * Resolved.Swerve.wheelRadiusMeters()
            / Resolved.Swerve.driveGearRatio() / model.KtNMPerAmp * model.rOhms;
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
