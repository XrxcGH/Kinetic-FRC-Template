package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/** Hardware-abstraction layer for the {@link Intake} (pivot + roller). See {@code arm.ArmIO}. */
public interface IntakeIO {

    /** Its name in BootSeed and ZeroWatch. A copy of this mechanism needs another one, here only. */
    String NAME = "Intake";

    @AutoLog
    class IntakeIOInputs {
        public boolean pivotConnected = false;
        public boolean pivotRestarted = false; // it lost power and came back
        public boolean noZeroAtBoot = false; // its position at startup could not be trusted, see BootSeed
        public double readTimeSec = 0.0; // when these values were read; the subsystem sets it
        public double pivotPositionDeg = 0.0;
        public double pivotVelocityDegPerSec = 0.0;
        public double pivotAppliedVolts = 0.0;
        public double pivotSupplyCurrentAmps = 0.0;

        public boolean rollerConnected = false;
        public boolean rollerRestarted = false; // a SPARK lost power and came back, without the live values
        public double rollerAppliedVolts = 0.0;
        public double rollerSupplyCurrentAmps = 0.0;
        // The two signals the jam detector reads. STATOR current (not supply) is
        // the one that pins at a stall, and the velocity is what tells a roller
        // straining through a pile of game pieces apart from one that is not
        // turning at all. Both are logged, so a jam can be found in a match log.
        public double rollerStatorCurrentAmps = 0.0;
        public double rollerVelocityRps = 0.0; // rotor rot/s (no gear ratio configured)
    }

    default void updateInputs(IntakeIOInputs inputs) {}

    default void setPivotAngle(double degrees) {}

    default void setPivotNeutral() {}

    default void setRoller(double dutyCycle) {}

    /** Re-apply pivot closed-loop gains live (Phoenix units: volts per mechanism rotation). */
    default void setPivotGains(double kP, double kI, double kD, double kG) {}

    /** Re-apply the pivot's Motion Magic profile live (deg/s, deg/s^2). */
    default void setPivotMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {}

    /** REV MAXMotion profile-REGENERATION tolerance for the pivot (deg); a no-op
     *  on a Kraken. See {@code ElevatorIO.setProfileTolerance} for why it exists. */
    default void setPivotProfileTolerance(double toleranceDegrees) {}

    /** Re-apply the pivot's travel soft limits live (degrees). Reached only from
     *  a tunable marked {@code unsafeWhileEnabled()}, so the robot is disabled
     *  when this runs. */
    default void setPivotSoftLimits(double minDegrees, double maxDegrees) {}

    /**
     * Re-apply BOTH motors' current limits live (amps). Same enabled-freeze as
     * {@link #setPivotSoftLimits}. The roller's stator limit is load-bearing for
     * jam detection as well as for the motor: a wedged roller pins at that
     * number, and the stall threshold sits below it with headroom. On a NEO the
     * single smart current limit already acts on motor current, and that IO sets
     * it from the supply numbers and ignores the stator ones, so there a wedged
     * roller pins at the supply number.
     */
    default void setCurrentLimits(double pivotSupplyAmps, double pivotStatorAmps,
            double rollerSupplyAmps, double rollerStatorAmps) {}
}
