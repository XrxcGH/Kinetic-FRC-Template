// Based on AdvantageKit's template projects: Copyright (c) 2021-2026 Littleton Robotics.
// http://github.com/Mechanical-Advantage
// BSD license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.subsystems.swerve;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Hardware-abstraction layer for one swerve module (a drive motor + a steer
 * motor + an absolute steer encoder). Logged so the whole drivetrain replays
 * deterministically. REAL uses {@link ModuleIOTalonFX} (Kraken) or
 * {@link ModuleIONeo} (NEO) - selected by one constant,
 * {@link frc.robot.Constants.Hardware#DRIVE_MOTOR}; SIM uses
 * {@link ModuleIOSim}; REPLAY uses a no-op.
 *
 * Drive positions/velocities are in WHEEL radians (convert to meters with the
 * wheel radius); steer angles are {@link Rotation2d}.
 */
public interface ModuleIO {

    @AutoLog
    class ModuleIOInputs {
        public boolean driveConnected = false;
        public boolean driveRestarted = false; // it lost power and came back, so it counts from 0 again
        public double drivePositionRad = 0.0;
        public double driveVelocityRadPerSec = 0.0;
        public double driveAppliedVolts = 0.0;
        public double driveCurrentAmps = 0.0;

        public boolean turnConnected = false;
        public boolean turnEncoderConnected = false;
        public Rotation2d turnAbsolutePosition = new Rotation2d();
        public Rotation2d turnPosition = new Rotation2d();
        public double turnVelocityRadPerSec = 0.0;
        public double turnAppliedVolts = 0.0;
        public double turnCurrentAmps = 0.0;
        // The steer motor's own position, in WHEEL radians and in the direction
        // its positive output turns it (not the absolute encoder). Read by the
        // swerve calibration routine to measure the steer inversion.
        public double turnMotorPositionRad = 0.0;

        // Why this module must not drive (a setting that did not reach a device,
        // or a steering angle nobody knows), or "". Swerve refuses to drive then.
        public String problem = "";
        // The steer motor restarted and has no angle yet. Only this module gets no power then.
        public boolean steerLost = false;

        // High-frequency odometry samples for this loop (one entry per sample).
        public double[] odometryTimestamps = new double[0];
        public double[] odometryDrivePositionsRad = new double[0];
        public Rotation2d[] odometryTurnPositions = new Rotation2d[0];
    }

    default void updateInputs(ModuleIOInputs inputs) {}

    /** Open-loop drive voltage (used by SysId / characterization). */
    default void setDriveOpenLoop(double volts) {}

    /** Open-loop steer voltage. */
    default void setTurnOpenLoop(double volts) {}

    /** Closed-loop drive velocity in WHEEL radians/sec, plus an additional
     *  feedforward in VOLTS (e.g. PathPlanner's per-module wheel-force FF). */
    default void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {}

    /** Closed-loop steer angle. */
    default void setTurnPosition(Rotation2d rotation) {}

    default void setDriveBrakeMode(boolean enable) {}

    default void setTurnBrakeMode(boolean enable) {}

    /**
     * Re-apply the DRIVE closed-loop gains live, in the template's one source of
     * truth: volts, and WHEEL radians (see {@code SwerveConstants}). Each IO
     * converts to its own controller's native units, exactly as it does at boot.
     * Consumed by the {@code LoggedTunableNumber} wiring in {@link Swerve}.
     */
    default void setDriveGains(double kS, double kV, double kA, double kP) {}

    /** Re-apply the STEER closed-loop gains live (volts per wheel radian of
     *  error, and per wheel radian/sec of error change). */
    default void setTurnGains(double kP, double kD) {}

    /**
     * Re-apply the drive motor's current limit live (amps). Only ever reached
     * from a tunable marked {@code unsafeWhileEnabled()}, so the robot is
     * disabled when this runs: this number is how hard the drivetrain is allowed
     * to shove, and changing it mid-push is a change nobody asked the driver
     * about.
     */
    default void setDriveCurrentLimit(double amps) {}

    /** Re-apply the steer motor's current limit live (amps). Same enabled-freeze
     *  as {@link #setDriveCurrentLimit}. */
    default void setTurnCurrentLimit(double amps) {}

    /**
     * Write an encoder offset (rotations, into the absolute encoder's own
     * offset, so it is applied in exactly one place) and the two motor
     * inversions into the devices. Called by the swerve calibration routine:
     * with (0, false, false) while it measures, and with the values the module
     * runs with when it finishes or stops. Never called while enabled.
     */
    default void setCalibration(double encoderOffsetRotations, boolean driveInverted, boolean turnInverted) {}

    /** True while the calibration routine compares the steer motor with the encoder, so neither may be re-seeded. */
    default void setMeasuring(boolean measuring) {}
}
