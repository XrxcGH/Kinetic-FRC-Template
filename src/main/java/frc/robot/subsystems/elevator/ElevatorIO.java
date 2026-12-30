package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link Elevator}. See {@code arm.ArmIO} for the pattern. */
public interface ElevatorIO {

    /** Its name in BootSeed and ZeroWatch. A copy of this mechanism needs another one, here only. */
    String NAME = "Elevator";

    @AutoLog
    class ElevatorIOInputs {
        public boolean leaderConnected = false;
        public boolean leaderRestarted = false; // it lost power and came back
        public boolean noZeroAtBoot = false; // its position at startup could not be trusted, see BootSeed
        public double readTimeSec = 0.0; // when these values were read; the subsystem sets it
        public boolean followerConnected = false;
        public boolean followerRestarted = false;
        public double positionInches = 0.0;          // leader
        public double followerPositionInches = 0.0;  // for the sides-in-sync check
        public double velocityInchesPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double leaderSupplyCurrentAmps = 0.0;
        public double followerSupplyCurrentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    default void updateInputs(ElevatorIOInputs inputs) {}

    default void setPosition(double inches) {}

    default void setDutyCycle(double output) {}

    default void setNeutral() {}

    default void resetPosition(double inches) {}

    /** Open-loop VOLTS on the leader (for SysId characterization only). */
    default void setVolts(double volts) {}

    /** Re-apply closed-loop gains live (Phoenix units: volts per drum rotation).
     *  Consumed by the LoggedTunableNumber wiring in {@link Elevator}. */
    default void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {}

    /** Re-apply the Motion Magic profile live (inches/sec, inches/sec^2). */
    default void setMotionProfile(double maxVelocityInchesPerSec, double maxAccelInchesPerSec2) {}

    /**
     * Re-apply the REV MAXMotion profile-REGENERATION tolerance live (inches).
     * A no-op on a Kraken, which has no equivalent: this is the one tunable in
     * the template that only means something on one of the two motor families,
     * and it is kept because feeding it the wrong (tight) number throttles a NEO
     * mechanism to a crawl and there is no way to find that out except by moving
     * it and watching. See ElevatorConstants.MAXMOTION_PROFILE_TOLERANCE.
     */
    default void setProfileTolerance(double toleranceInches) {}

    /**
     * Re-apply the current limits live (amps). Only ever reached from a tunable
     * marked {@code unsafeWhileEnabled()}, so the robot is disabled when this
     * runs: a current limit is what stops a jammed carriage cooking its motors,
     * and moving it under a moving mechanism changes how hard that mechanism is
     * allowed to push mid-push. On a NEO the single smart current limit does the
     * stator limit's job, but it is set by the supply argument, and that IO
     * ignores the stator one (see ArmIONeo).
     */
    default void setCurrentLimits(double supplyAmps, double statorAmps) {}

    /**
     * Re-apply the travel soft limits live (inches). Same freeze as
     * {@link #setCurrentLimits}: these are the software hard stops, and they must
     * not move under a carriage that is already on its way to one of them.
     */
    default void setSoftLimits(double minInches, double maxInches) {}
}
