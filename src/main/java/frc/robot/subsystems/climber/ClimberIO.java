package frc.robot.subsystems.climber;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link Climber}. See {@code arm.ArmIO} for the pattern. */
public interface ClimberIO {

    /** Its name in BootSeed and ZeroWatch. A copy of this mechanism needs another one, here only. */
    String NAME = "Climber";

    @AutoLog
    class ClimberIOInputs {
        public boolean connected = false;
        public boolean restarted = false; // it lost power and came back
        public boolean noZeroAtBoot = false; // its position at startup could not be trusted, see BootSeed
        public double readTimeSec = 0.0; // when these values were read; the subsystem sets it
        public double positionRotations = 0.0;
        public double velocityRps = 0.0;
        public double appliedVolts = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    default void updateInputs(ClimberIOInputs inputs) {}

    default void setPosition(double rotations) {}

    default void setDutyCycle(double output) {}

    default void setNeutral() {}

    /** Re-apply closed-loop gains live (Phoenix units: volts per mechanism rotation). */
    default void setGains(double kP, double kI, double kD) {}

    /**
     * Re-apply the current limits live (amps). Only ever reached from a tunable
     * marked {@code unsafeWhileEnabled()}, so the robot is disabled when this
     * runs - which on a climber is the whole point, because "enabled" is when the
     * robot is hanging off it. On a NEO the single smart current limit already
     * acts on motor current. It is set by the supply number, and that IO ignores
     * the stator one (see {@link ClimberIONeo}).
     */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}

    /** Re-apply the travel soft limits live (mechanism rotations). Same
     *  enabled-freeze as {@link #setCurrentLimits}: these are what stop the winch
     *  spooling past the end of its rope. */
    default void setSoftLimits(double minRotations, double maxRotations) {}
}
