package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link Shooter}. See {@code arm.ArmIO} for the pattern. */
public interface ShooterIO {

    @AutoLog
    class ShooterIOInputs {
        public boolean topConnected = false;
        public boolean restarted = false; // a SPARK lost power and came back, without the live values
        public boolean bottomConnected = false;
        public double topRps = 0.0;
        public double bottomRps = 0.0;
        public double topAppliedVolts = 0.0;
        public double bottomAppliedVolts = 0.0;
        public double topSupplyCurrentAmps = 0.0;
        public double bottomSupplyCurrentAmps = 0.0;
    }

    default void updateInputs(ShooterIOInputs inputs) {}

    default void setVelocity(double topRps, double bottomRps) {}

    default void setNeutral() {}

    /** Re-apply closed-loop gains live (Phoenix units: volts per wheel rot/s). */
    default void setGains(double kP, double kI, double kD, double kS, double kV) {}

    /**
     * Re-apply both flywheels' current limits live (amps). Only ever reached from
     * a tunable marked {@code unsafeWhileEnabled()}, so the robot is disabled when
     * this runs. On a NEO the single smart current limit already acts on motor
     * current, and that IO sets it from the supply number and ignores the stator one.
     */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}
}
