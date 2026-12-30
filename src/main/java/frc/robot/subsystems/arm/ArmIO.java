package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware-abstraction layer for the {@link Arm}.
 *
 * This is the pattern that makes AdvantageKit DETERMINISTIC REPLAY possible:
 *  - {@link ArmIOInputs} holds every value the subsystem reads FROM hardware.
 *    The {@code @AutoLog} annotation generates {@code ArmIOInputsAutoLogged},
 *    which serializes these to the log and (in REPLAY mode) reads them back.
 *  - {@code updateInputs()} fills that struct (from real signals, or from the
 *    physics sim), and the subsystem then makes ALL decisions from the struct -
 *    never from hardware directly - so re-running the code on a log reproduces
 *    the exact same behavior.
 *  - The output methods (setAngle, ...) are how the subsystem commands hardware.
 *
 * REAL and SIM both use {@link ArmIOTalonFX}; REPLAY uses a bare {@code ArmIO(){}}
 * whose default no-op methods leave the inputs to be supplied by the log.
 */
public interface ArmIO {

    /** Its name in BootSeed and ZeroWatch. A copy of this mechanism needs another one, here only. */
    String NAME = "Arm";

    @AutoLog
    class ArmIOInputs {
        public boolean connected = false;
        public boolean restarted = false; // it lost power and came back
        public boolean noZeroAtBoot = false; // its position at startup could not be trusted, see BootSeed
        public double readTimeSec = 0.0; // when these values were read; the subsystem sets it
        public double positionDeg = 0.0;
        public double velocityDegPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    /** Refresh {@code inputs} from hardware (or advance + read the sim). */
    default void updateInputs(ArmIOInputs inputs) {}

    /** Command a closed-loop angle in degrees (Motion Magic). */
    default void setAngle(double degrees) {}

    /** Command an open-loop duty cycle (-1..1) for manual control. */
    default void setDutyCycle(double output) {}

    /** Coast/idle the motor. */
    default void setNeutral() {}

    /** Re-seed the sensor to a known angle (degrees). */
    default void resetPosition(double degrees) {}

    /** Re-apply closed-loop gains live (units: volts per mechanism rotation,
     *  Phoenix convention - each IO converts to its controller's native units).
     *  Consumed by the LoggedTunableNumber wiring in {@link Arm}. */
    default void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {}

    /** Re-apply the Motion Magic profile live (deg/s, deg/s^2). */
    default void setMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {}

    /** REV MAXMotion profile-REGENERATION tolerance (deg); a no-op on a Kraken.
     *  See {@code ElevatorIO.setProfileTolerance} for why it is exposed at all. */
    default void setProfileTolerance(double toleranceDegrees) {}

    /**
     * Re-apply the current limits live (amps). Only ever reached from a tunable
     * marked {@code unsafeWhileEnabled()}, so the robot is disabled when this
     * runs. On a NEO the single smart current limit does the stator limit's job,
     * but it is set by the supply argument, and that IO ignores the stator one
     * (see {@link ArmIONeo}).
     */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}

    /** Re-apply the travel soft limits live (degrees). Same enabled-freeze as
     *  {@link #setCurrentLimits}: these are the arm's software hard stops. */
    default void setSoftLimits(double minDegrees, double maxDegrees) {}
}
