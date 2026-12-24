package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link Turret}. See {@code arm.ArmIO} for the pattern. */
public interface TurretIO {

    @AutoLog
    class TurretIOInputs {
        public boolean connected = false;
        public boolean restarted = false; // it lost power and came back
        public boolean noZeroAtBoot = false; // it sent no position at startup
        public double positionDeg = 0.0;
        public double velocityDegPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    default void updateInputs(TurretIOInputs inputs) {}

    /** Position hold to an angle (degrees), with an optional mechanism velocity
     *  feedforward (rotations/sec) so the turret can stay field-locked while the
     *  chassis spins. */
    default void setAngle(double degrees, double velocityRps) {}

    default void setDutyCycle(double output) {}

    default void setNeutral() {}

    /** Re-apply closed-loop gains live (Phoenix units: volts per mechanism rotation). */
    default void setGains(double kP, double kI, double kD, double kS, double kV) {}

    /** Re-apply the current limits live (amps). Reached only from a tunable marked
     *  {@code unsafeWhileEnabled()}, so the robot is disabled when this runs. */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}

    /**
     * Re-apply the travel soft limits live (degrees). These are the wire wrap: a
     * turret that keeps rotating past them tears out its own harness, which is
     * why the edit is frozen while the robot is enabled.
     */
    default void setSoftLimits(double minDegrees, double maxDegrees) {}
}
