package frc.robot.subsystems.swerve;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.Constants.SwerveConstants;

/**
 * One swerve module: wraps a {@link ModuleIO}, converts wheel radians to meters,
 * optimizes/cosine-scales the commanded state, and exposes its state/position.
 */
public class Module {

    private final ModuleIO io;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final int index;

    public Module(ModuleIO io, int index) {
        this.io = io;
        this.index = index;
    }

    /** Refresh + log this module's inputs. Called once per loop by {@link Swerve}. */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Swerve/Module" + index, inputs);
    }

    // Motor model for converting a wheel force feedforward to volts - matched to
    // the configured drive motor (Kraken kT/R differ from NEO by ~2.7x).
    private static final DCMotor DRIVE_MOTOR_MODEL =
        SwerveConstants.MODULE_MOTOR == SwerveConstants.ModuleMotor.KRAKEN
            ? DCMotor.getKrakenX60(1) : DCMotor.getNEO(1);

    /** Command a module state (optimized so the wheel never turns more than 90 deg). */
    public SwerveModuleState runSetpoint(SwerveModuleState state) {
        return runSetpoint(state, Translation2d.kZero);
    }

    /**
     * Command a module state plus a robot-relative wheel-force feedforward (N),
     * e.g. PathPlanner's per-module force vector. The force is projected onto
     * the wheel direction AFTER optimization (so a flipped wheel flips the FF)
     * and converted to volts through the drive motor model.
     */
    public SwerveModuleState runSetpoint(SwerveModuleState state, Translation2d wheelForceNewtons) {
        // Copy first: optimize() mutates in place, and the caller logs the ORIGINAL
        // setpoint separately from the optimized one returned here.
        SwerveModuleState optimized = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
        optimized.optimize(getAngle());
        // Scale speed by the cosine of the steering error to reduce skew while the
        // wheel is still rotating to its target angle.
        optimized.speedMetersPerSecond *= optimized.angle.minus(getAngle()).getCos();

        // Force along the (optimized) wheel direction -> wheel torque -> motor
        // torque -> amps -> volts of extra feedforward.
        double forceAlongWheel = wheelForceNewtons.rotateBy(optimized.angle.unaryMinus()).getX();
        double motorTorque = forceAlongWheel * SwerveConstants.WHEEL_RADIUS_METERS / SwerveConstants.DRIVE_GEAR_RATIO;
        double ffVolts = motorTorque / DRIVE_MOTOR_MODEL.KtNMPerAmp * DRIVE_MOTOR_MODEL.rOhms;
        if (!Double.isFinite(ffVolts)) {
            ffVolts = 0.0; // never forward a NaN into a motor controller
        }

        io.setDriveVelocity(optimized.speedMetersPerSecond / SwerveConstants.WHEEL_RADIUS_METERS, ffVolts);
        io.setTurnPosition(optimized.angle);
        return optimized;
    }

    /** Drive open-loop at a voltage with the wheel pointed straight (SysId). */
    public void runCharacterization(double volts) {
        io.setTurnPosition(new Rotation2d());
        io.setDriveOpenLoop(volts);
    }

    public void stop() {
        io.setDriveOpenLoop(0.0);
        io.setTurnOpenLoop(0.0);
    }

    public void setBrakeMode(boolean enable) {
        io.setDriveBrakeMode(enable);
        io.setTurnBrakeMode(enable);
    }

    // Live tuning passes through to the IO unchanged: the gains are declared once
    // for the whole drivetrain in Swerve, in volts and wheel radians, and each IO
    // converts them to its controller's units. Re-applying a config does not
    // command motion.
    public void setDriveGains(double kS, double kV, double kA, double kP) {
        io.setDriveGains(kS, kV, kA, kP);
    }

    public void setTurnGains(double kP, double kD) {
        io.setTurnGains(kP, kD);
    }

    public void setDriveCurrentLimit(double amps) { io.setDriveCurrentLimit(amps); }

    public void setTurnCurrentLimit(double amps) { io.setTurnCurrentLimit(amps); }

    public Rotation2d getAngle() { return inputs.turnPosition; }
    public boolean isConnected() {
        return inputs.driveConnected && inputs.turnConnected && inputs.turnEncoderConnected;
    }
    public double getPositionMeters() { return inputs.drivePositionRad * SwerveConstants.WHEEL_RADIUS_METERS; }
    public double getVelocityMetersPerSec() { return inputs.driveVelocityRadPerSec * SwerveConstants.WHEEL_RADIUS_METERS; }

    public SwerveModulePosition getPosition() { return new SwerveModulePosition(getPositionMeters(), getAngle()); }
    public SwerveModuleState getState() { return new SwerveModuleState(getVelocityMetersPerSec(), getAngle()); }

    /** Drive position in wheel radians (for wheel-radius characterization). */
    public double getWheelRadiusCharacterizationRadians() { return inputs.drivePositionRad; }

    /** Drive velocity in wheel rad/s (for feedforward characterization). */
    public double getFFCharacterizationVelocity() { return inputs.driveVelocityRadPerSec; }

    // High-frequency odometry samples collected this loop (see PhoenixOdometryThread).
    public double[] getOdometryTimestamps() { return inputs.odometryTimestamps; }
    public double[] getOdometryDrivePositionsRad() { return inputs.odometryDrivePositionsRad; }
    public Rotation2d[] getOdometryTurnPositions() { return inputs.odometryTurnPositions; }
}
