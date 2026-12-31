// Based on AdvantageKit's template projects: Copyright (c) 2021-2026 Littleton Robotics.
// http://github.com/Mechanical-Advantage
// BSD license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.subsystems.swerve;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Hardware-abstraction layer for the drivetrain's IMU (gyro). Logged so heading
 * replays deterministically. REAL uses {@link GyroIOPigeon2}; SIM/REPLAY use a
 * no-op (the {@link Swerve} subsystem then integrates heading from the module
 * deltas, which is exactly what a real robot falls back to if the gyro drops out).
 */
public interface GyroIO {

    @AutoLog
    class GyroIOInputs {
        public boolean connected = false;
        public boolean restarted = false; // it lost power and came back, so its yaw starts at 0 again
        public Rotation2d yawPosition = new Rotation2d();
        public double yawVelocityRadPerSec = 0.0;

        // High-frequency odometry samples (empty unless a real Pigeon feeds them).
        public double[] odometryYawTimestamps = new double[0];
        public Rotation2d[] odometryYawPositions = new Rotation2d[0];
    }

    default void updateInputs(GyroIOInputs inputs) {}
}
