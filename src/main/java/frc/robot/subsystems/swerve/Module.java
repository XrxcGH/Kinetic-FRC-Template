// Based on AdvantageKit's template projects: Copyright (c) 2021-2026 Littleton Robotics.
// http://github.com/Mechanical-Advantage
// BSD license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.subsystems.swerve;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;

import frc.robot.Constants;
import frc.robot.hardware.Resolved;
import frc.robot.hardware.SwerveCalibration;

/**
 * One swerve module: wraps a {@link ModuleIO}, converts wheel radians to meters,
 * optimizes/cosine-scales the commanded state, and exposes its state/position.
 *
 * <p>A REFUSED module (every module while any one has no measured or typed
 * encoder offset or inversion on a real robot, or while the calibration
 * routine runs; {@link Swerve} refuses all four together)
 * commands neutral output on every call that would otherwise move it. A wrong
 * steer inversion turns the steer loop into positive feedback and spins the
 * wheel, so a guess is never driven.
 */
public class Module {

    private final ModuleIO io;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final int index;
    private boolean refused = false;

    private static final double MAX_STEP_MARGIN_RAD = 1.0; // about 5 cm of driving
    private double[] drivePositionsRad = new double[0];
    private double driveOffsetRad = 0.0;
    private double lastRawRad = Double.NaN;
    private double answeredTime = Double.NaN; // of the last sample that the motor really sent
    private static final int LOOPS_AFTER_GAP = 3;
    private static final int LOOPS_AFTER_RESTART = 10; // the report and the wrong count do not arrive together
    private int loopsAfterGap = 0;
    private int loopsAfterRestart = 0;
    private double lastSampleTime = Double.NaN;
    // For each sample: the part of the step that is believed, but can still turn out to be a
    // restart, because the report can come later than the wrong count (see OdometryReplay).
    private double[] doubtfulMeters = new double[0];
    private final Alert driveRestartedAlert;

    public Module(ModuleIO io, int index) {
        this.io = io;
        this.index = index;
        driveRestartedAlert = new Alert("Swerve module " + index + ": the drive encoder jumped, so its motor "
            + "controller probably lost power for a moment. The jump was left out of the pose. Check its power "
            + "wires, and check the pose.", AlertType.kWarning);
    }

    /** Refuse (or allow again) every command that would move this module. */
    public void setRefused(boolean refused) {
        this.refused = refused;
        if (refused) {
            stop();
        }
    }

    public boolean isRefused() { return refused; }

    /** Write an encoder offset and inversions into the devices (see {@link ModuleIO#setCalibration}). */
    public void setCalibration(double encoderOffsetRotations, boolean driveInverted, boolean turnInverted) {
        io.setCalibration(encoderOffsetRotations, driveInverted, turnInverted);
    }

    /** See {@link ModuleIO#setMeasuring}. */
    public void setMeasuring(boolean measuring) { io.setMeasuring(measuring); }

    /** Why this module must not drive, or "" (see {@link ModuleIO.ModuleIOInputs#problem}). */
    public String problem() { return inputs.problem; }

    /** This loop's readings for the calibration routine, in rotations. */
    public SwerveCalibration.Routine.Reading calibrationReading() {
        return new SwerveCalibration.Routine.Reading(
            // An encoder that did not take the measuring settings gives no usable reading.
            inputs.problem.isEmpty() ? inputs.turnAbsolutePosition.getRotations() : Double.NaN,
            inputs.turnMotorPositionRad / (2.0 * Math.PI),
            inputs.drivePositionRad / (2.0 * Math.PI));
    }

    /** Refresh + log this module's inputs. Called once per loop by {@link Swerve}. */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Swerve/Module" + index, inputs);
        dropImpossibleSteps();
    }

    /**
     * A drive controller that loses power for a moment comes back counting from zero,
     * and the pose would jump by meters. A step that no wheel can roll in that time is
     * therefore left out, and the count goes on from where it was.
     *
     * <p>After a gap in the answers (a loose CAN wire) the whole distance of the gap
     * arrives in one step. That one is real, so the time counts from the last answer.
     * Only a controller that reports a restart gets the limit of a single loop, and when
     * the report comes late, {@link Swerve} takes the step of the gap out of the pose.
     */
    private void dropImpossibleSteps() {
        double[] raw = inputs.odometryDrivePositionsRad;
        drivePositionsRad = new double[raw.length];
        doubtfulMeters = new double[raw.length];
        if (inputs.driveRestarted) {
            loopsAfterRestart = LOOPS_AFTER_RESTART;
        }
        if (!inputs.driveConnected) {
            loopsAfterGap = LOOPS_AFTER_GAP;
            Arrays.fill(drivePositionsRad, positionRad()); // nothing new is known
            return;
        }
        double time = answeredTime;
        for (int i = 0; i < raw.length; i++) {
            time = i < inputs.odometryTimestamps.length ? inputs.odometryTimestamps[i] : time;
            if (!Double.isNaN(lastRawRad)) {
                double step = raw[i] - lastRawRad;
                double seconds = loopsAfterRestart > 0 ? Constants.LOOP_PERIOD_SECS : Math.max(0.0, time - answeredTime);
                boolean explained = fitsSpeed(step, time - answeredTime) || fitsSpeed(step, time - lastSampleTime);
                if (Math.abs(step) > possibleRad(seconds) && !explained) {
                    driveOffsetRad -= step;
                    driveRestartedAlert.set(true);
                } else if (Math.abs(step) > possibleRad(Constants.LOOP_PERIOD_SECS) && !explained) {
                    doubtfulMeters[i] = step * Resolved.Swerve.wheelRadiusMeters();
                }
            }
            lastRawRad = raw[i];
            lastSampleTime = time;
            drivePositionsRad[i] = positionRad();
        }
        if (raw.length == 0) {
            return;
        }
        // Old samples can still come first after a gap, so its time counts a little longer.
        if (loopsAfterGap > 0 && !Double.isNaN(answeredTime)) {
            loopsAfterGap--;
        } else {
            answeredTime = time;
        }
        if (loopsAfterRestart > 0) {
            loopsAfterRestart--;
        }
    }

    /** In a slow loop a wheel really rolls farther, and its speed says so. */
    private boolean fitsSpeed(double stepRad, double seconds) {
        return Math.abs(stepRad - inputs.driveVelocityRadPerSec * seconds) <= possibleRad(0.0);
    }

    /** True in the loop in which the drive motor says that it restarted. */
    public boolean hasDriveRestarted() { return inputs.driveRestarted; }

    /** For each odometry sample, the meters of its step that can still turn out to be a restart. */
    public double[] getOdometryDoubtfulMeters() { return doubtfulMeters; }

    /** A late report came, and the step was taken out of the pose. */
    public void noteStepTakenBack() { driveRestartedAlert.set(true); }

    /** The farthest that a wheel can roll in this time, with a margin. */
    private static double possibleRad(double seconds) {
        return MAX_STEP_MARGIN_RAD + 1.5 * seconds
            * Resolved.Swerve.maxLinearSpeedMps() / Resolved.Swerve.wheelRadiusMeters();
    }

    private double positionRad() {
        return (Double.isNaN(lastRawRad) ? inputs.drivePositionRad : lastRawRad) + driveOffsetRad;
    }

    // Motor model for converting a wheel force feedforward to volts - matched to
    // the configured drive motor (Kraken kT/R differ from NEO by ~2.7x).
    private static final DCMotor DRIVE_MOTOR_MODEL = Resolved.Swerve.driveDcMotor(1);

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
        if (refused) {
            stop();
            return new SwerveModuleState(0.0, getAngle());
        }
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
        double motorTorque = forceAlongWheel * Resolved.Swerve.wheelRadiusMeters() / Resolved.Swerve.driveGearRatio();
        double ffVolts = motorTorque / DRIVE_MOTOR_MODEL.KtNMPerAmp * DRIVE_MOTOR_MODEL.rOhms;
        if (!Double.isFinite(ffVolts)) {
            ffVolts = 0.0; // never forward a NaN into a motor controller
        }

        io.setDriveVelocity(optimized.speedMetersPerSecond / Resolved.Swerve.wheelRadiusMeters(), ffVolts);
        io.setTurnPosition(optimized.angle);
        return optimized;
    }

    /** Drive open-loop at a voltage with the wheel pointed straight (SysId). */
    public void runCharacterization(double volts) {
        if (refused) {
            stop();
            return;
        }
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

    /** True while the module gets no power because it does not know its steering angle. */
    public boolean isSteerLost() { return inputs.steerLost; }

    public Rotation2d getAngle() { return inputs.turnPosition; }
    public boolean isConnected() {
        return inputs.driveConnected && inputs.turnConnected && inputs.turnEncoderConnected;
    }
    public double getPositionMeters() { return positionRad() * Resolved.Swerve.wheelRadiusMeters(); }
    public double getVelocityMetersPerSec() { return inputs.driveVelocityRadPerSec * Resolved.Swerve.wheelRadiusMeters(); }

    public SwerveModulePosition getPosition() { return new SwerveModulePosition(getPositionMeters(), getAngle()); }
    public SwerveModuleState getState() { return new SwerveModuleState(getVelocityMetersPerSec(), getAngle()); }

    /** Drive position in wheel radians (for wheel-radius characterization). */
    public double getWheelRadiusCharacterizationRadians() { return inputs.drivePositionRad; }

    /** Drive velocity in wheel rad/s (for feedforward characterization). */
    public double getFFCharacterizationVelocity() { return inputs.driveVelocityRadPerSec; }

    // High-frequency odometry samples collected this loop (see PhoenixOdometryThread).
    public double[] getOdometryTimestamps() { return inputs.odometryTimestamps; }
    public double[] getOdometryDrivePositionsRad() { return drivePositionsRad; }
    public Rotation2d[] getOdometryTurnPositions() { return inputs.odometryTurnPositions; }
}
