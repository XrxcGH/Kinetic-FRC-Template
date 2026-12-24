package frc.robot.subsystems.endeffector;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link EndEffector}. See {@code arm.ArmIO} for the pattern. */
public interface EndEffectorIO {

    @AutoLog
    class EndEffectorIOInputs {
        public boolean connected = false;
        public boolean restarted = false; // a SPARK lost power and came back, without the live values
        public double velocityRps = 0.0;
        public double appliedVolts = 0.0;
        public double supplyCurrentAmps = 0.0;
    }

    default void updateInputs(EndEffectorIOInputs inputs) {}

    default void setDutyCycle(double output) {}

    /**
     * Re-apply the current limits live (amps). Only ever reached from a tunable
     * marked {@code unsafeWhileEnabled()}, so the robot is disabled when this
     * runs. On a NEO the single smart current limit already acts on motor
     * current, so that IO uses the stator number and ignores the supply one.
     */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}
}
