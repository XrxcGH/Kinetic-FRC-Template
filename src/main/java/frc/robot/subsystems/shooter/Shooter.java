package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.filter.Debouncer;

import frc.robot.Constants.ShooterConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a two-wheel shooter, top
 * and bottom Kraken X60 flywheels held at a target surface speed with
 * VelocityVoltage. The {@link frc.robot.Superstructure} sets the speed (from
 * {@link frc.robot.util.AimingCalculator} when shooting on the move) and reads
 * {@link #isAtSpeed()} to gate feeding.
 */
public class Shooter implements Mechanism {

    private final ShooterIO io;
    private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

    private boolean running = false;
    private double targetTopRps = 0.0;
    private double targetBottomRps = 0.0;

    // "At speed" must HOLD for the debounce window before the gate CHANGES, in
    // either direction (kBoth). Rising: a single in-window sample during spin-up
    // must not release a ball. Falling: feeding a ball is what dips the wheel, so
    // without the falling half the act of firing slams its own gate shut, the
    // feeder stops, the wheel recovers, the gate reopens - a stutter that costs
    // most of a robot's sustained shooting rate.
    //
    // NOT final, because the window is live-tunable and a Debouncer's time is
    // fixed at construction: an edit replaces the filter (see periodic()).
    private Debouncer atSpeedDebouncer =
        new Debouncer(ShooterConstants.AT_SPEED_DEBOUNCE_SEC, Debouncer.DebounceType.kBoth);
    // The debounced answer, computed ONCE per loop in periodic(). A Debouncer
    // advances its timer every time you ask it, so a gate that recomputed itself
    // inside isAtSpeed() would run at double speed the moment anything else (the
    // dashboard, an LED pattern) also asked. Caching makes the getter free to
    // call from anywhere.
    private boolean atSpeed = false;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. Published under /Tuning while the runtime tuning switch is
    // on (an FMS locks them out), clamped to the declared range ON THE ROBOT, and
    // re-applied through the IO on change.
    //
    // THIS SUBSYSTEM IS THE WORKED EXAMPLE for the tuning protocol
    // (TUNING-PROTOCOL.md at the repository root). Every tunable here declares a
    // TunableSpec, which is what lets a dashboard draw a labeled, bounded control
    // for somebody who does not read Java, and what lets the ROBOT refuse a value
    // outside the range no matter what sent it.
    //
    // The group is the job, not the class: the turret shares it, because nobody
    // fixes a miss without looking at both the aim and the speed.
    //
    // The ranges are deliberately roomy at the top end (tuning is the act of
    // finding out where the number belongs) and hard-stopped where a value stops
    // meaning anything: a flywheel P gain of 2.0 already saturates the motor on a
    // 6 rot/s error, so nothing above it is a gain, it is a typo.
    //
    // NOT here: GEAR_RATIO, the CAN IDs, the inversions, the launch-point
    // geometry and the distance lookup tables. The first four describe what the
    // robot is; the tables are a shape rather than a number, and the live answer
    // for them is the shot trim below. See the comments beside them in
    // ShooterConstants.
    // ------------------------------------------------------------------
    private static final String GROUP = "Shooting";

    private final LoggedTunableNumber kP = new LoggedTunableNumber(
        TunableSpec.number("Shooter/kP", ShooterConstants.kP)
            .label("Shooter P gain")
            .group(GROUP)
            .unit("volts per rotation/sec of error")
            .range(0.0, 2.0)
            .step(0.005)
            .constant("ShooterConstants.kP")
            .describe("How hard the shooter pushes to fix a speed error. Higher recovers "
                    + "from a shot faster; too high makes the wheel buzz and overshoot.")
            .build());
    private final LoggedTunableNumber kI = new LoggedTunableNumber(
        TunableSpec.number("Shooter/kI", ShooterConstants.kI)
            .label("Shooter I gain")
            .group(GROUP)
            .unit("volts per rotation of accumulated error")
            .range(0.0, 0.5)
            .step(0.001)
            .constant("ShooterConstants.kI")
            .describe("Corrects a speed that is consistently a little off. Usually leave "
                    + "this at zero on a flywheel; the feedforward is the better fix.")
            .build());
    private final LoggedTunableNumber kD = new LoggedTunableNumber(
        TunableSpec.number("Shooter/kD", ShooterConstants.kD)
            .label("Shooter D gain")
            .group(GROUP)
            .unit("volts per rotation/sec/sec of error change")
            .range(0.0, 0.5)
            .step(0.001)
            .constant("ShooterConstants.kD")
            .describe("Damps the correction. Raise it only if the wheel oscillates after "
                    + "a shot; a flywheel rarely needs any.")
            .build());
    private final LoggedTunableNumber kS = new LoggedTunableNumber(
        TunableSpec.number("Shooter/kS", ShooterConstants.kS)
            .label("Shooter static feedforward")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 2.0)
            .step(0.01)
            .constant("ShooterConstants.kS")
            .describe("The voltage it takes just to overcome friction and get the wheel "
                    + "turning at all. Raise it until a tiny command actually spins up.")
            .build());
    private final LoggedTunableNumber kV = new LoggedTunableNumber(
        TunableSpec.number("Shooter/kV", Resolved.Shooter.kV())
            .label("Shooter velocity feedforward")
            .group(GROUP)
            .unit("volts per rotation/sec")
            .range(LiveRanges.min("Shooter/kV"), LiveRanges.max("Shooter/kV"))
            .step(0.001)
            .constant("ShooterConstants.kV")
            .describe("The voltage per unit of speed. Set it so the wheel roughly reaches "
                    + "the commanded speed with the P gain at zero; the PID only trims.")
            .build());
    private final LoggedTunableNumber trimRps = new LoggedTunableNumber(
        TunableSpec.number("Shooter/TrimRps", 0.0)
            .label("Shot trim")
            .group(GROUP)
            .unit("rotations/sec")
            .range(-15.0, 15.0)
            .step(0.5)
            // No "constant" field: this one has no home in Constants.java on
            // purpose. A trim that stays useful is a trim that was folded back
            // into the distance table, which is the description's job to say.
            .describe("Nudges EVERY shot faster or slower without editing the distance "
                    + "table. Short shots: raise it. Long shots: lower it. To keep a "
                    + "value, add it to each row of ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS.")
            .build());

    private final LoggedTunableNumber idleRps = new LoggedTunableNumber(
        TunableSpec.number("Shooter/IdleRps", ShooterConstants.IDLE_RPS)
            .label("Shooter: speed while waiting to shoot")
            .group(GROUP)
            .unit("rotations/sec")
            .range(0.0, 100.0)
            .step(1.0)
            .constant("ShooterConstants.IDLE_RPS")
            .describe("The speed the wheels are kept spinning at while the robot is carrying "
                    + "a piece it means to shoot. Climbing from a dead stop takes far longer "
                    + "than recovering from one shot, so idling just under your slowest real "
                    + "shot makes the FIRST shot of a volley as good as the fifth. Set it to "
                    + "zero to let the wheels stop, which is also what a robot with no shooter "
                    + "wants.")
            .build());
    private final LoggedTunableNumber atSpeedToleranceRps = new LoggedTunableNumber(
        TunableSpec.number("Shooter/AtSpeedTolerance", ShooterConstants.AT_SPEED_TOLERANCE_RPS)
            .label("Shooter: how far BELOW speed still counts as ready")
            .group(GROUP)
            .unit("rotations/sec")
            .range(0.25, 15.0)
            .step(0.25)
            .constant("ShooterConstants.AT_SPEED_TOLERANCE_RPS")
            .describe("How far under the commanded speed the wheel may be and still be allowed "
                    + "to fire. Tighten it if shots fall short; loosen it if the robot never "
                    + "gets around to shooting.")
            .build());
    private final LoggedTunableNumber atSpeedOverspeedRps = new LoggedTunableNumber(
        TunableSpec.number("Shooter/AtSpeedOverspeedAllowance",
                ShooterConstants.AT_SPEED_OVERSPEED_ALLOWANCE_RPS)
            .label("Shooter: how far ABOVE speed still counts as ready")
            .group(GROUP)
            .unit("rotations/sec")
            .range(0.5, 30.0)
            .step(0.5)
            .constant("ShooterConstants.AT_SPEED_OVERSPEED_ALLOWANCE_RPS")
            .describe("The same window on the fast side, and it is deliberately more generous: "
                    + "a slightly fast wheel throws long into a target that has some depth, "
                    + "while a slow one simply misses. Keeping it wide also stops the gate "
                    + "stalling on the small overshoot that follows every recovery.")
            .build());
    private final LoggedTunableNumber atSpeedDebounceSec = new LoggedTunableNumber(
        TunableSpec.number("Shooter/AtSpeedDebounce", ShooterConstants.AT_SPEED_DEBOUNCE_SEC)
            .label("Shooter: how long ready must hold")
            .group(GROUP)
            .unit("seconds")
            .range(0.0, 0.5)
            .step(0.01)
            .constant("ShooterConstants.AT_SPEED_DEBOUNCE_SEC")
            .describe("How long the wheel must stay in its window before the robot changes its "
                    + "mind about being ready, in BOTH directions. Raise it if firing stutters "
                    + "- one shot, pause, one shot - because that is the wheel dipping as a "
                    + "piece goes through and shutting its own gate.")
            .build());

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Shooter/SupplyCurrentLimit", Resolved.Shooter.supplyCurrentLimit())
            .label("Shooter: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Shooter/SupplyCurrentLimit"), LiveRanges.max("Shooter/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ShooterConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Shooter/SupplyCurrentLimit",
                    "How much current the flywheels may draw from the battery. Protects the "
                    + "battery and the breaker, not the motors. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Shooter/StatorCurrentLimit", Resolved.Shooter.statorCurrentLimit())
            .label("Shooter: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Shooter/StatorCurrentLimit"), LiveRanges.max("Shooter/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ShooterConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Shooter/StatorCurrentLimit",
                    "The limit that protects the flywheel motors. It is set generously on "
                    + "purpose: every piece knocks the wheel down, and recovering from that is "
                    + "a short hard pull that should not be throttled. Takes effect the next "
                    + "time the robot is disabled."))
            .build());

    // A once-per-loop snapshot of the trim, because setSpeed() is called from the
    // Superstructure at arbitrary points in the loop and a target that can shift
    // underneath two consecutive calls is a target nobody can reason about.
    //
    // It is NOT a safety measure, and an earlier comment here claimed it was.
    // trimRps.get() enforces every lockout by itself: get() and hasChanged() both
    // run the same refresh(), so neither one is a way around the FMS check, the
    // tuning switch, the clamp or the enabled-freeze. There is no unguarded read
    // of a tunable to be had, which is the point of putting the gates on the read
    // path instead of on the write path.
    private double appliedTrimRps = 0.0;

    public Shooter(ShooterIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Shooter"; }
    @Override public void holdStill() { stop(); }
    @Override public boolean isZeroLost() { return false; } // it counts no position
    @Override public boolean isNearStowed() { return true; } // it only spins

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Shooter", inputs);

        if (kP.hasChanged() | kI.hasChanged() | kD.hasChanged()
                | kS.hasChanged() | kV.hasChanged() | inputs.restarted) {
            io.setGains(kP.get(), kI.get(), kD.get(), kS.get(), kV.get());
        }
        if (trimRps.hasChanged()) {
            appliedTrimRps = trimRps.get();
        }
        if (atSpeedDebounceSec.hasChanged()) {
            // A Debouncer's window is fixed when it is built, so an edit means a
            // new filter. It starts with the gate CLOSED, which is the safe way
            // round: the wheel has to earn "ready" again over the new window
            // rather than inheriting it from the old one.
            atSpeedDebouncer = new Debouncer(atSpeedDebounceSec.get(), Debouncer.DebounceType.kBoth);
        }
        // Declared unsafeWhileEnabled, so these two only ever report a change
        // while the robot is DISABLED; the edit is held until then. Re-applying a
        // config does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }

        // isConnected() is in here too, so that a motor that answers again has to earn "at speed" again.
        boolean rawAtSpeed = isConnected() && running && !(targetTopRps == 0.0 && targetBottomRps == 0.0)
            && withinWindow(inputs.topRps, targetTopRps)
            && withinWindow(inputs.bottomRps, targetBottomRps);
        atSpeed = atSpeedDebouncer.calculate(rawAtSpeed);

        if (running) {
            io.setVelocity(targetTopRps, targetBottomRps);
        } else {
            io.setNeutral();
        }
    }

    public void setSpeed(double rps) { setSpeed(rps, rps); }

    public void setSpeed(double topRps, double bottomRps) {
        targetTopRps = topRps + appliedTrimRps;
        targetBottomRps = bottomRps + appliedTrimRps;
        running = true;
    }

    /**
     * Holds the wheels at the idle speed instead of letting them coast to a stop.
     * Use it in the states where a shot is coming (the Superstructure calls it
     * from HOLD): climbing from zero to full is far slower than recovering from
     * one ball, so idling is what makes the FIRST ball of a volley as good as the
     * fifth. Falls back to {@link #stop()} when the idle speed is 0, so a robot
     * with no shooter is unaffected.
     */
    public void idle() {
        double idle = idleRps.get();
        if (idle > 0.0) {
            setSpeed(idle);
        } else {
            stop();
        }
    }

    @Override
    public void stop() {
        targetTopRps = 0.0;
        targetBottomRps = 0.0;
        running = false;
    }

    public double getTopRps() { return inputs.topRps; }
    public double getBottomRps() { return inputs.bottomRps; }
    @Override
    public boolean isConnected() { return inputs.topConnected && inputs.bottomConnected; }

    @AutoLogOutput(key = "Shooter/TargetTopRps")
    public double getTargetTopRps() { return targetTopRps; }

    /** True when both wheels have HELD the at-speed window for the debounce time.
     *  This is the gate that decides when a ball may be fed. Computed in
     *  periodic(); safe to call as often as you like. */
    @AutoLogOutput(key = "Shooter/AtSpeed")
    public boolean isAtSpeed() { return atSpeed && isConnected(); } // a silent motor keeps its last speed

    /**
     * The at-speed window, which is deliberately NOT symmetric. A wheel still
     * climbing to speed throws SHORT and misses; a wheel slightly fast throws
     * long, and a real target has depth, so a shot from a slightly fast wheel
     * still scores. Allowing a generous overspeed also stops the gate stalling on
     * the small overshoot that follows every recovery.
     */
    private boolean withinWindow(double actualRps, double targetRps) {
        double error = actualRps - targetRps; // positive = faster than asked
        return error >= -atSpeedToleranceRps.get()
            && error <= atSpeedOverspeedRps.get();
    }
}
