package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.Constants.ElevatorConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;
import frc.robot.util.TunableSpec;
import frc.robot.util.ZeroWatch;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a linear elevator, two
 * Kraken X60 (right following left), Motion Magic in inches with static gravity
 * compensation. Copy this whole package for any linear position mechanism.
 *
 * {@code implements Subsystem} ONLY so SysId (a command-based external tool) can
 * require it during characterization - it is never registered with the scheduler
 * and has no default command. This is the CHARACTERIZATION EXEMPLAR for
 * mechanisms: run the SysId routines from Test mode, fit kS/kV/kG/kA in the
 * WPILib SysId tool, and copy the pattern to other mechanisms as needed.
 */
public class Elevator implements Subsystem, Mechanism {

    private enum ControlMode { POSITION, DUTY_CYCLE, NEUTRAL, CHARACTERIZING }

    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

    private ControlMode mode = ControlMode.NEUTRAL;
    private boolean sidesStopped = false;
    private boolean followerForgot = false; // it restarted, so it counts from another place until both are zeroed
    private final Debouncer apartDebouncer = new Debouncer(0.1); // one late reading is not a fault
    private final Debouncer agreeDebouncer = new Debouncer(0.5); // right after a restart its old count can still arrive
    private final ZeroWatch zero = new ZeroWatch(ElevatorIO.NAME);
    private double targetInches = 0.0;
    private double manualOutput = 0.0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES (TUNING-PROTOCOL.md; Shooter.java is the worked example)
    //
    // The group is "Reaching and placing" rather than "Elevator" on purpose. A
    // driver does not think in Java packages; they think "the thing that lifts
    // the game piece up to score it", which on this robot is the elevator, the
    // arm and the wrist working together. Putting the three in one group means
    // the person raising a scoring height finds the arm angle that goes with it
    // on the same screen.
    //
    // Every range below is a statement about THIS mechanism, not a round number:
    // the travel bounds come from the shipped soft limits, the height presets
    // cannot be dragged outside the travel, and each gain stops where the value
    // stops meaning anything rather than at the next power of ten.
    // ------------------------------------------------------------------
    private static final String GROUP = "Reaching and placing";

    private final LoggedTunableNumber kP = new LoggedTunableNumber(
        TunableSpec.number("Elevator/kP", ElevatorConstants.kP)
            .label("Elevator: how hard it pushes to its height (P)")
            .group(GROUP)
            .unit("volts per drum rotation of error")
            .range(0.0, 60.0)
            .step(0.25)
            .constant("ElevatorConstants.kP")
            .describe("How hard the elevator pushes when it is not where it was told to be. "
                    + "Raise it if the carriage stops short; lower it if the carriage "
                    + "bounces past the height and shakes.")
            .build());
    private final LoggedTunableNumber kI = new LoggedTunableNumber(
        TunableSpec.number("Elevator/kI", ElevatorConstants.kI)
            .label("Elevator: fixes a small permanent error (I)")
            .group(GROUP)
            .unit("volts per drum rotation of accumulated error")
            .range(0.0, 5.0)
            .step(0.01)
            .constant("ElevatorConstants.kI")
            .describe("Slowly builds up extra push when the carriage settles a little below "
                    + "its target every time. Usually leave it at zero and raise the "
                    + "gravity number instead.")
            .build());
    private final LoggedTunableNumber kD = new LoggedTunableNumber(
        TunableSpec.number("Elevator/kD", ElevatorConstants.kD)
            .label("Elevator: damping (D)")
            .group(GROUP)
            .unit("volts per drum rotation/sec of error change")
            .range(0.0, 5.0)
            .step(0.01)
            .constant("ElevatorConstants.kD")
            .describe("Slows the carriage as it approaches the target. Raise it if the "
                    + "elevator overshoots and rocks back and forth.")
            .build());
    private final LoggedTunableNumber kS = new LoggedTunableNumber(
        TunableSpec.number("Elevator/kS", ElevatorConstants.kS)
            .label("Elevator: voltage to just start moving")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 2.0)
            .step(0.01)
            .constant("ElevatorConstants.kS")
            .describe("The push it takes to beat friction and get the carriage creeping at "
                    + "all. Raise it until a tiny command actually produces motion.")
            .build());
    private final LoggedTunableNumber kV = new LoggedTunableNumber(
        TunableSpec.number("Elevator/kV", Resolved.Elevator.kV())
            .label("Elevator: voltage per unit of speed")
            .group(GROUP)
            .unit("volts per drum rotation/sec")
            .range(LiveRanges.min("Elevator/kV"), LiveRanges.max("Elevator/kV"))
            .step(0.005)
            .constant("ElevatorConstants.kV")
            .describe("How much voltage it takes to hold a given climbing speed. Set this "
                    + "well and the P number only has to trim.")
            .build());
    private final LoggedTunableNumber kG = new LoggedTunableNumber(
        TunableSpec.number("Elevator/kG", ElevatorConstants.kG)
            .label("Elevator: voltage to hold itself up")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 6.0)
            .step(0.02)
            .constant("ElevatorConstants.kG")
            .describe("Constant push that cancels the weight of the carriage. Set it so the "
                    + "elevator stays put on its own, then tune everything else. Too high "
                    + "and it creeps upward when told to hold still.")
            .build());

    private final LoggedTunableNumber maxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Elevator/MaxVelocity", Resolved.Elevator.maxVelocity())
            .label("Elevator: top travel speed")
            .group(GROUP)
            .unit("inches per second")
            .range(LiveRanges.min("Elevator/MaxVelocity"), LiveRanges.max("Elevator/MaxVelocity"))
            .step(1.0)
            .constant("ElevatorConstants.MAX_VELOCITY")
            .describe("How fast the carriage is allowed to move between heights. Lower it if "
                    + "the whole robot rocks when the elevator runs.")
            .build());
    private final LoggedTunableNumber maxAcceleration = new LoggedTunableNumber(
        TunableSpec.number("Elevator/MaxAcceleration", Resolved.Elevator.maxAcceleration())
            .label("Elevator: how briskly it gets up to speed")
            .group(GROUP)
            .unit("inches per second squared")
            .range(LiveRanges.min("Elevator/MaxAcceleration"), LiveRanges.max("Elevator/MaxAcceleration"))
            .step(5.0)
            .constant("ElevatorConstants.MAX_ACCELERATION")
            .describe("How hard the carriage is allowed to start and stop. This is usually "
                    + "the number to lower first when the robot tips or a belt skips.")
            .build());
    // NEO only; a no-op on a Kraken. See ElevatorIO.setProfileTolerance.
    private final LoggedTunableNumber profileTolerance = new LoggedTunableNumber(
        TunableSpec.number("Elevator/ProfileTolerance", ElevatorConstants.MAXMOTION_PROFILE_TOLERANCE)
            .label("Elevator: NEO profile lag allowance")
            .group(GROUP)
            .unit("inches")
            .range(0.5, 20.0)
            .step(0.5)
            .constant("ElevatorConstants.MAXMOTION_PROFILE_TOLERANCE")
            .describe("NEO motors only, and it does nothing on a Kraken. How far behind plan "
                    + "the carriage may fall before the plan is redrawn. Keep it LOOSE: too "
                    + "SMALL a value makes a NEO elevator crawl.")
            .build());

    private final LoggedTunableNumber allowedError = new LoggedTunableNumber(
        TunableSpec.number("Elevator/AllowedError", ElevatorConstants.ALLOWED_ERROR)
            .label("Elevator: how close counts as arrived")
            .group(GROUP)
            .unit("inches")
            .range(0.05, 3.0)
            .step(0.05)
            .constant("ElevatorConstants.ALLOWED_ERROR")
            .describe("How near the target height the carriage must be before the robot "
                    + "calls itself ready to score. Too big and it scores early and misses.")
            .build());
    private final LoggedTunableNumber atTargetMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Elevator/AtTargetMaxVelocity", ElevatorConstants.AT_TARGET_MAX_VELOCITY)
            .label("Elevator: how slow counts as stopped")
            .group(GROUP)
            .unit("inches per second")
            .range(0.1, 10.0)
            .step(0.1)
            .constant("ElevatorConstants.AT_TARGET_MAX_VELOCITY")
            .describe("The carriage must also be moving slower than this to count as arrived. "
                    + "Without it the robot says \"ready\" while swinging through the height. "
                    + "Lower it if \"ready\" flickers on while the elevator is still moving.")
            .build());
    private final LoggedTunableNumber syncTolerance = new LoggedTunableNumber(
        TunableSpec.number("Elevator/SyncTolerance", ElevatorConstants.SYNC_TOLERANCE_INCHES)
            .label("Elevator: allowed disagreement between the two motors")
            .group(GROUP)
            .unit("inches")
            .range(0.1, 6.0)
            .step(0.1)
            .constant("ElevatorConstants.SYNC_TOLERANCE_INCHES")
            .describe("If the two sides of the elevator report heights further apart than "
                    + "this, a belt is slipping or something is binding, and the dashboard "
                    + "says so. Lower it to catch slip earlier.")
            .build());
    private final LoggedTunableNumber manualSpeedLimit = new LoggedTunableNumber(
        TunableSpec.number("Elevator/ManualSpeedLimit", ElevatorConstants.MANUAL_SPEED_LIMIT)
            .label("Elevator: manual stick speed cap")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.05, 1.0)
            .step(0.05)
            .constant("ElevatorConstants.MANUAL_SPEED_LIMIT")
            .describe("The most power the operator's stick can send when driving the "
                    + "elevator by hand. Keep it low; this mode has no profile to protect "
                    + "the mechanism.")
            .build());

    // Preset heights. Bounded by the SHIPPED travel, not by the live soft limits:
    // widening where a robot may go is a redeploy-level decision, and a preset
    // that could be dragged past the shipped travel would be a preset that
    // commands the carriage into a hard stop the moment somebody also widened the
    // soft limit. Within the travel, these are the single most-adjusted numbers
    // on any robot at an event.
    private final LoggedTunableNumber stowedHeight = presetHeight(
        "Elevator/StowedHeight", ElevatorConstants.Preset.STOWED, "stowed",
        "Where the carriage sits when the robot is just driving around. Usually all "
            + "the way down.");
    private final LoggedTunableNumber lowHeight = presetHeight(
        "Elevator/LowHeight", ElevatorConstants.Preset.LOW, "low",
        "The height the elevator goes to for the LOW scoring position.");
    private final LoggedTunableNumber midHeight = presetHeight(
        "Elevator/MidHeight", ElevatorConstants.Preset.MID, "middle",
        "The height the elevator goes to for the MIDDLE scoring position.");
    private final LoggedTunableNumber highHeight = presetHeight(
        "Elevator/HighHeight", ElevatorConstants.Preset.HIGH, "high",
        "The height the elevator goes to for the HIGH scoring position.");

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Elevator/SupplyCurrentLimit", Resolved.Elevator.supplyCurrentLimit())
            .label("Elevator: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Elevator/SupplyCurrentLimit"), LiveRanges.max("Elevator/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ElevatorConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Elevator/SupplyCurrentLimit",
                    "How much current the elevator may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Elevator/StatorCurrentLimit", Resolved.Elevator.statorCurrentLimit())
            .label("Elevator: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Elevator/StatorCurrentLimit"), LiveRanges.max("Elevator/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ElevatorConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Elevator/StatorCurrentLimit",
                    "The limit that actually protects the motors and gearbox when the "
                    + "carriage jams. Lower it if a motor gets hot or a gearbox strips; raise "
                    + "it only if the elevator cannot lift its own weight. Takes effect the "
                    + "next time the robot is disabled."))
            .build());
    private final LoggedTunableNumber minPosition = new LoggedTunableNumber(
        TunableSpec.number("Elevator/MinPosition", ElevatorConstants.MIN_POSITION)
            .label("Elevator: lowest it may go")
            .group(GROUP)
            .unit("inches")
            .range(-5.0, 20.0)
            .step(0.25)
            .unsafeWhileEnabled()
            .constant("ElevatorConstants.MIN_POSITION")
            .describe("The software floor. The elevator refuses to be driven below it. Takes "
                    + "effect the next time the robot is disabled.")
            .build());
    private final LoggedTunableNumber maxPosition = new LoggedTunableNumber(
        TunableSpec.number("Elevator/MaxPosition", ElevatorConstants.MAX_POSITION)
            .label("Elevator: highest it may go")
            .group(GROUP)
            .unit("inches")
            .range(1.0, 80.0)
            .step(0.25)
            .unsafeWhileEnabled()
            .constant("ElevatorConstants.MAX_POSITION")
            .describe("The software ceiling, which is what stops the carriage hitting the top "
                    + "of its travel. Measure before you raise it. Takes effect the next time "
                    + "the robot is disabled.")
            .build());
    private final TravelLimits travel = new TravelLimits("Elevator", minPosition, maxPosition);

    /** One scoring height, bounded by the shipped travel. See the block comment above. */
    private static LoggedTunableNumber presetHeight(
            String key, ElevatorConstants.Preset preset, String name, String description) {
        return new LoggedTunableNumber(
            TunableSpec.number(key, preset.inches())
                .label("Elevator: " + name + " height")
                .group(GROUP)
                .unit("inches")
                .range(ElevatorConstants.MIN_POSITION, ElevatorConstants.MAX_POSITION)
                .step(0.25)
                .unsafeWhileEnabled() // the state machine asks for it every loop, so an edit would move it
                .constant("ElevatorConstants.Preset." + preset.name())
                .describe(description)
                .build());
    }

    // SysId characterization: drives raw volts through the IO (soft limits stay
    // active as the safety net) and logs the state for the WPILib SysId tool.
    private final SysIdRoutine sysId;

    public Elevator(ElevatorIO io) {
        this.io = io;
        sysId = new SysIdRoutine(
            new SysIdRoutine.Config(null, Volts.of(ElevatorConstants.SYSID_STEP_VOLTS),
                Seconds.of(ElevatorConstants.SYSID_TIMEOUT_SEC),
                state -> Logger.recordOutput("Elevator/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(voltage -> this.io.setVolts(voltage.in(Volts)), null, this));
    }

    @Override public String getName() { return "Elevator"; }
    @Override public void holdStill() { holdCurrentPosition(); }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        inputs.readTimeSec = Timer.getFPGATimestamp();
        Logger.processInputs("Elevator", inputs);
        zero.update(inputs.leaderConnected, inputs.leaderRestarted, inputs.noZeroAtBoot, inputs.positionInches,
            inputs.velocityInchesPerSec, travel.length(), inputs.readTimeSec);

        followerForgot |= inputs.followerRestarted;
        // One that restarts while the elevator is down counts right. A later stop then has another reason.
        if (agreeDebouncer.calculate(!inputs.followerRestarted && isConnected() && sidesInSync())) {
            followerForgot = false;
        }
        // A SPARK that lost power has forgotten the live values, so it gets them all again.
        boolean restarted = inputs.leaderRestarted || inputs.followerRestarted;
        // Non-short-circuit OR so every tunable's change edge is consumed each
        // loop; see TUNING-PROTOCOL.md for why "||" would drop edits.
        if (kP.hasChanged() | kI.hasChanged() | kD.hasChanged()
                | kS.hasChanged() | kV.hasChanged() | kG.hasChanged() | restarted) {
            io.setGains(kP.get(), kI.get(), kD.get(), kS.get(), kV.get(), kG.get());
        }
        if (maxVelocity.hasChanged() | maxAcceleration.hasChanged() | restarted) {
            io.setMotionProfile(maxVelocity.get(), maxAcceleration.get());
        }
        if (profileTolerance.hasChanged() | restarted) {
            io.setProfileTolerance(profileTolerance.get());
        }
        // The two below are declared unsafeWhileEnabled, so hasChanged() only ever
        // reports true while the robot is DISABLED - the edit is held until then.
        // Nothing here commands motion: re-applying a config does not move a
        // motor.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        if (travel.hasChanged()) {
            io.setSoftLimits(travel.min(), travel.max());
            // Re-clamp the standing target into the new travel. Without this the
            // subsystem would keep asking for a height the motor controller now
            // refuses, and "at target" would never come true again.
            targetInches = clampToTravel(targetInches);
        } else if (restarted) {
            io.setSoftLimits(travel.min(), travel.max());
        }

        switch (mustStop() ? ControlMode.NEUTRAL : mode) {
            case POSITION: io.setPosition(targetInches); break;
            case DUTY_CYCLE: io.setDutyCycle(manualOutput); break;
            case NEUTRAL: io.setNeutral(); break;
            case CHARACTERIZING: break; // SysId is commanding volts directly
        }
    }

    /** SysId quasistatic sweep (run from Test mode; see RobotContainer). */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return characterize(sysId.quasistatic(direction));
    }

    /** SysId dynamic step (run from Test mode; see RobotContainer). */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return characterize(sysId.dynamic(direction));
    }

    /** Ends a SysId test after SYSID_MAX_TRAVEL_INCHES, and stops the motors however it ends. */
    private Command characterize(Command test) {
        double[] start = new double[1];
        return test
            .beforeStarting(() -> {
                start[0] = getPositionInches();
                mode = ControlMode.CHARACTERIZING;
            })
            .until(() -> Math.abs(getPositionInches() - start[0]) >= ElevatorConstants.SYSID_MAX_TRAVEL_INCHES)
            .finallyDo(() -> stop());
    }

    /** Drive to a named height. The heights themselves are live-tunable. */
    public void setGoal(ElevatorConstants.Preset preset) {
        switch (preset) {
            case STOWED: setPosition(stowedHeight.get()); break;
            case LOW: setPosition(lowHeight.get()); break;
            case MID: setPosition(midHeight.get()); break;
            case HIGH: setPosition(highHeight.get()); break;
        }
    }

    public void setPosition(double inches) {
        if (!Double.isFinite(inches)) {
            holdCurrentPosition(); // NaN passes through every min and max
            return;
        }
        targetInches = clampToTravel(inches);
        mode = ControlMode.POSITION;
    }

    /** The travel bounds, which are themselves live (and frozen while enabled). */
    private double clampToTravel(double inches) {
        return travel.clamp(inches);
    }

    /** Holds exactly here, also when it was pushed past a soft limit by hand: holding must not move it. */
    public void holdCurrentPosition() {
        targetInches = getPositionInches();
        mode = ControlMode.POSITION;
    }

    /** True within a tenth of its travel from the stowed position. */
    @Override
    public boolean isNearStowed() {
        return Math.abs(getPositionInches() - stowedHeight.get()) <= 0.1 * travel.length();
    }

    public void setManual(double speed) {
        if (Math.abs(speed) >= ElevatorConstants.MANUAL_DEADBAND) {
            manualOutput = clamp(speed * manualSpeedLimit.get(), 1.0);
            mode = ControlMode.DUTY_CYCLE;
        } else if (mode == ControlMode.DUTY_CYCLE) {
            holdCurrentPosition();
        }
    }

    @Override
    public void stop() { mode = ControlMode.NEUTRAL; }

    public void resetEncoder() { io.resetPosition(0); targetInches = 0.0; followerForgot = false; zero.zeroed(); }

    private static double clamp(double v, double limit) { return Math.max(-limit, Math.min(limit, v)); }

    public double getPositionInches() { return inputs.positionInches; }
    @Override
    public boolean isConnected() { return inputs.leaderConnected && inputs.followerConnected; }
    /** True after its motor controller restarted and forgot the position. */
    @Override
    public boolean isZeroLost() { return zero.isLost(); }

    @AutoLogOutput(key = "Elevator/TargetInches")
    public double getTargetInches() { return targetInches; }

    /** At target means close AND slow (see Arm). Both thresholds are live. */
    @AutoLogOutput(key = "Elevator/AtTarget")
    public boolean isAtTarget() {
        return inputs.leaderConnected // a silent motor keeps its last height
            && Math.abs(inputs.positionInches - targetInches) <= allowedError.get()
            && Math.abs(inputs.velocityInchesPerSec) <= atTargetMaxVelocity.get();
    }

    /**
     * Pushing on while one side hangs behind bends the elevator, so it stops. Only at
     * three times the tolerance that raises the alert: the two motors are read a moment
     * apart, and a fast elevator moves an inch in that moment.
     */
    private boolean mustStop() {
        boolean apart = apartDebouncer.calculate(sidesApartInches() > 3.0 * syncTolerance.get());
        // Once stopped it stays stopped until somebody disables the robot, or it would
        // start again whenever the sides sink back together, and stop again.
        sidesStopped = apart || sidesStopped && !DriverStation.isDisabled();
        return zero.isLost() || sidesStopped;
    }

    /** True after the sides were too far apart, until the robot is disabled: the elevator gets no power. */
    public boolean isStoppedForSides() { return sidesStopped; }

    /** True after the follower lost power: its count is wrong by the height at which that happened. */
    public boolean followerForgotItsHeight() { return followerForgot; }

    private double sidesApartInches() {
        return inputs.leaderConnected && inputs.followerConnected
            ? Math.abs(inputs.positionInches - inputs.followerPositionInches) : 0.0;
    }

    /**
     * True when both sides agree; a persistent mismatch means slippage/binding. A
     * follower that does not answer sends no position to compare: isConnected() says so.
     */
    public boolean sidesInSync() {
        return sidesApartInches() <= syncTolerance.get();
    }
}
