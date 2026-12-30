package frc.robot.subsystems.wrist;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link Wrist}. See {@code arm.ArmIO} for the pattern. */
public interface WristIO {

    /** Its name in BootSeed and ZeroWatch. A copy of this mechanism needs another one, here only. */
    String NAME = "Wrist";

    @AutoLog
    class WristIOInputs {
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

    default void updateInputs(WristIOInputs inputs) {}

    default void setAngle(double degrees) {}

    default void setDutyCycle(double output) {}

    default void setNeutral() {}

    default void resetPosition(double degrees) {}

    /** Re-apply closed-loop gains live (Phoenix units: volts per mechanism rotation). */
    default void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {}

    /** Re-apply the Motion Magic profile live (deg/s, deg/s^2). */
    default void setMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {}

    /** REV MAXMotion profile-REGENERATION tolerance (deg); a no-op on a Kraken. */
    default void setProfileTolerance(double toleranceDegrees) {}

    /** Re-apply the current limits live (amps). Reached only from a tunable marked
     *  {@code unsafeWhileEnabled()}, so the robot is disabled when this runs. */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}

    /** Re-apply the travel soft limits live (degrees). Same enabled-freeze. */
    default void setSoftLimits(double minDegrees, double maxDegrees) {}
}
