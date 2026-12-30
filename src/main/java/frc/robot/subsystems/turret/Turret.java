package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants;
import frc.robot.Constants.TurretConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;
import frc.robot.util.TunableSpec;
import frc.robot.util.ZeroWatch;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a limited-travel turret, one
 * Kraken X60 with a plain position hold (PositionVoltage) and soft limits.
 * The {@link frc.robot.Superstructure} feeds it the aim angle from
 * {@link frc.robot.util.AimingCalculator} (shoot on the move).
 */
public class Turret implements Mechanism {

    private enum ControlMode { POSITION, DUTY_CYCLE, NEUTRAL }

    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

    private ControlMode mode = ControlMode.NEUTRAL;
    private final ZeroWatch zero = new ZeroWatch(TurretIO.NAME);
    private double targetDegrees = 0.0;
    private double targetVelocityRps = 0.0;
    private double manualOutput = 0.0;
    // True when the last requested angle was outside the turret's travel and had
    // to be trimmed. Without this, a shot the turret physically cannot make looks
    // perfect: the aim is silently cut to the limit, and isAtTarget() then
    // measures error against that trimmed number and reports success.
    private boolean targetClamped = false;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. Published under /Tuning while the runtime tuning switch is
    // on (an FMS locks them out), clamped to the declared range ON THE ROBOT, and
    // re-applied through the IO on change. TUNING-PROTOCOL.md is the contract.
    //
    // The group is the job, not the class: a turret exists to point a shot at
    // something, so it shares a screen with the flywheels. Nobody tunes an aim
    // without also looking at the shot.
    //
    // NOT here: GEAR_RATIO, MOTOR_ID and INVERTED. A gear ratio is a count of
    // teeth and the other two are wiring. See the comments beside them in
    // TurretConstants.
    // ------------------------------------------------------------------
    private static final String GROUP = "Shooting";

    private final LoggedTunableNumber kP = new LoggedTunableNumber(
        TunableSpec.number("Turret/kP", TurretConstants.kP)
            .label("Turret: how hard it holds its aim (P)")
            .group(GROUP)
            .unit("volts per rotation of error")
            .range(0.0, 120.0)
            .step(0.5)
            .constant("TurretConstants.kP")
            .describe("How hard the turret twists when it is not pointing where it was told. "
                    + "Raise it if the turret is slow to come on target; lower it if the "
                    + "turret hunts back and forth around the aim.")
            .build());
    private final LoggedTunableNumber kI = new LoggedTunableNumber(
        TunableSpec.number("Turret/kI", TurretConstants.kI)
            .label("Turret: fixes a small permanent error (I)")
            .group(GROUP)
            .unit("volts per rotation of accumulated error")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("TurretConstants.kI")
            .describe("Builds up extra twist when the turret settles a degree or two off every "
                    + "time. Try raising the friction number below first.")
            .build());
    private final LoggedTunableNumber kD = new LoggedTunableNumber(
        TunableSpec.number("Turret/kD", TurretConstants.kD)
            .label("Turret: damping (D)")
            .group(GROUP)
            .unit("volts per rotation/sec of error change")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("TurretConstants.kD")
            .describe("Slows the turret as it arrives. Raise it if the turret swings past the "
                    + "aim and comes back.")
            .build());
    private final LoggedTunableNumber kS = new LoggedTunableNumber(
        TunableSpec.number("Turret/kS", TurretConstants.kS)
            .label("Turret: voltage to just start moving")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 2.0)
            .step(0.01)
            .constant("TurretConstants.kS")
            .describe("The push it takes to beat friction and get the turret creeping at all. "
                    + "A turret that stops a degree short every time usually needs this.")
            .build());
    private final LoggedTunableNumber kV = new LoggedTunableNumber(
        TunableSpec.number("Turret/kV", Resolved.Turret.kV())
            .label("Turret: voltage per unit of speed")
            .group(GROUP)
            .unit("volts per rotation/sec")
            .range(LiveRanges.min("Turret/kV"), LiveRanges.max("Turret/kV"))
            .step(0.01)
            .constant("TurretConstants.kV")
            .describe("How much voltage it takes to keep the turret turning at a given speed. "
                    + "It is what lets the turret stay pointed at the target while the whole "
                    + "robot spins underneath it.")
            .build());

    private final LoggedTunableNumber allowedError = new LoggedTunableNumber(
        TunableSpec.number("Turret/AllowedError", TurretConstants.ALLOWED_ERROR)
            .label("Turret: how close counts as on target")
            .group(GROUP)
            .unit("degrees")
            .range(0.25, 10.0)
            .step(0.25)
            .constant("TurretConstants.ALLOWED_ERROR")
            .describe("How near its aim the turret must be before the robot is willing to "
                    + "shoot. Tighten it if shots miss left and right; loosen it if the robot "
                    + "hesitates and never fires.")
            .build());
    private final LoggedTunableNumber atTargetMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Turret/AtTargetMaxVelocity", TurretConstants.AT_TARGET_MAX_VELOCITY)
            .label("Turret: how slow counts as settled")
            .group(GROUP)
            .unit("degrees per second")
            .range(1.0, 120.0)
            .step(1.0)
            .constant("TurretConstants.AT_TARGET_MAX_VELOCITY")
            .describe("The turret must also be turning slower than this, compared with the aim "
                    + "it follows, to count as on target. Lower it if the robot fires while the turret is still sweeping "
                    + "through the aim.")
            .build());
    private final LoggedTunableNumber manualSpeedLimit = new LoggedTunableNumber(
        TunableSpec.number("Turret/ManualSpeedLimit", TurretConstants.MANUAL_SPEED_LIMIT)
            .label("Turret: manual stick speed cap")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.02, 0.5)
            .step(0.01)
            .constant("TurretConstants.MANUAL_SPEED_LIMIT")
            .describe("Nothing in this template uses it yet: no stick drives the turret. "
                    + "The most power a stick may send when aiming the turret by "
                    + "hand. Keep it low: hand control drives straight at the travel limits "
                    + "with nothing slowing it down first.")
            .build());

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Turret/SupplyCurrentLimit", Resolved.Turret.supplyCurrentLimit())
            .label("Turret: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Turret/SupplyCurrentLimit"), LiveRanges.max("Turret/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("TurretConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Turret/SupplyCurrentLimit",
                    "How much current the turret may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Turret/StatorCurrentLimit", Resolved.Turret.statorCurrentLimit())
            .label("Turret: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Turret/StatorCurrentLimit"), LiveRanges.max("Turret/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("TurretConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Turret/StatorCurrentLimit",
                    "The limit that protects the motor when the turret runs into the end of "
                    + "its travel and sits there straining. Lower it if the motor gets hot. "
                    + "Takes effect the next time the robot is disabled."))
            .build());
    // These two ARE the wire wrap. Widening them while the turret is spinning is
    // how a wiring harness gets torn out, which is why the edit waits for the next
    // disable - and why the range stops well short of a full extra turn.
    private final LoggedTunableNumber minAngle = new LoggedTunableNumber(
        TunableSpec.number("Turret/MinAngle", TurretConstants.MIN_ANGLE)
            .label("Turret: furthest it may turn one way")
            .group(GROUP)
            .unit("degrees")
            .range(-270.0, 0.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("TurretConstants.MIN_ANGLE")
            .describe("The software stop on one side. Set it inside whatever the wiring can "
                    + "physically take, because past this point the harness is what stops the "
                    + "turret. Takes effect the next time the robot is disabled.")
            .build());
    private final LoggedTunableNumber maxAngle = new LoggedTunableNumber(
        TunableSpec.number("Turret/MaxAngle", TurretConstants.MAX_ANGLE)
            .label("Turret: furthest it may turn the other way")
            .group(GROUP)
            .unit("degrees")
            .range(0.0, 270.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("TurretConstants.MAX_ANGLE")
            .describe("The software stop on the other side. Same warning as the one above. "
                    + "Takes effect the next time the robot is disabled.")
            .build());
    private final TravelLimits travel = new TravelLimits("Turret", minAngle, maxAngle);

    // How fast the aim moves (degrees per second) while it follows a target.
    private final LinearFilter targetRate = LinearFilter.movingAverage(5);
    private double trackingRate = 0.0;
    private boolean tracking = false;     // the aim follows a target in this loop
    private boolean wasTracking = false;  // and in the loop before
    private double previousTarget = 0.0;

    public Turret(TurretIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Turret"; }
    @Override public void holdStill() { holdCurrentAngle(); }
    @Override public boolean isNearStowed() { return true; } // it turns in place, so it cannot tip the robot

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        inputs.readTimeSec = Timer.getFPGATimestamp();
        Logger.processInputs("Turret", inputs);
        zero.update(inputs.connected, inputs.restarted, inputs.noZeroAtBoot, inputs.positionDeg,
            inputs.velocityDegPerSec, travel.length(), inputs.readTimeSec);

        // Non-short-circuit OR so every tunable's change edge is consumed each loop.
        // A SPARK that lost power has forgotten the live values, so "restarted" sends them all again.
        if (kP.hasChanged() | kI.hasChanged() | kD.hasChanged()
                | kS.hasChanged() | kV.hasChanged() | inputs.restarted) {
            io.setGains(kP.get(), kI.get(), kD.get(), kS.get(), kV.get());
        }
        // Declared unsafeWhileEnabled, so these only ever report a change while
        // the robot is DISABLED; the edit is held until then. Re-applying a config
        // does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        if (travel.hasChanged()) {
            io.setSoftLimits(travel.min(), travel.max());
            // Pull the standing aim back into the new travel. Without this the
            // turret would keep asking for an angle the controller now refuses and
            // would never report being on target again. Re-running the clamp also
            // re-states TargetClamped honestly for the narrowed travel.
            targetDegrees = clamp(targetDegrees);
        } else if (inputs.restarted) {
            io.setSoftLimits(travel.min(), travel.max());
        }

        updateTrackingRate();

        switch (zero.isLost() ? ControlMode.NEUTRAL : mode) {
            case POSITION: io.setAngle(targetDegrees, targetVelocityRps); break;
            case DUTY_CYCLE: io.setDutyCycle(manualOutput); break;
            case NEUTRAL: io.setNeutral(); break;
        }
    }

    /**
     * Measured here, once per loop, and not where the angle is set: the state machine
     * first sets every mechanism to its safe default and then aims, in the same loop.
     */
    private void updateTrackingRate() {
        double rate = (targetDegrees - previousTarget) / Constants.LOOP_PERIOD_SECS;
        // A faster one is a step to a new aim, not something to follow: a turret that
        // sweeps toward it must not count as on target on the way.
        if (tracking && wasTracking && Math.abs(rate) <= TurretConstants.MAX_TRACKING_RATE) {
            // Averaged over a few loops, because the aim jitters with the pose.
            trackingRate = targetRate.calculate(rate);
            // With the speed of the aim the turret goes along with it. Without, it only starts
            // to turn when it is already behind, and a shot from a driving robot never counts.
            targetVelocityRps = trackingRate / 360.0;
        } else {
            targetRate.reset();
            trackingRate = 0.0;
        }
        wasTracking = tracking;
        previousTarget = targetDegrees;
    }

    /** Aim to an angle (degrees). */
    public void setAngle(double degrees) {
        if (!Double.isFinite(degrees)) {
            degrees = targetDegrees; // NaN passes through every min and max
        }
        targetDegrees = clamp(degrees);
        targetVelocityRps = 0.0;
        tracking = false;
        mode = ControlMode.POSITION;
    }

    /**
     * Aim at a target that moves, seen from the robot. The turret is told how fast the aim
     * moves (see {@link #updateTrackingRate}); in the first loop, and when the aim moves
     * faster than MAX_TRACKING_RATE, only how fast the robot turns.
     */
    public void setAngleWithChassisFF(double degrees, double chassisOmegaRadPerSec) {
        if (!Double.isFinite(degrees) || !Double.isFinite(chassisOmegaRadPerSec)) {
            setAngle(degrees);
            return;
        }
        targetDegrees = clamp(degrees);
        tracking = true;
        targetVelocityRps = -chassisOmegaRadPerSec / (2.0 * Math.PI); // rad/s -> turret rot/s, counter-rotating
        mode = ControlMode.POSITION;
    }

    /**
     * True when the turret was asked to point somewhere outside its travel and
     * the request had to be trimmed to a limit. The shooting gate reads this and
     * refuses to fire: a shot the mechanism cannot physically make should be held
     * on to, not thrown away.
     *
     * A turret with more than a full turn of travel can often reach a "blocked"
     * bearing by unwrapping the other way around instead of clamping. That is
     * worth building once your wire management allows it; clamping is the honest
     * answer until then.
     */
    @AutoLogOutput(key = "Turret/TargetClamped")
    public boolean isTargetClamped() { return targetClamped; }

    /** Holds exactly here, also when it was pushed past a soft limit by hand: holding must not move it. */
    public void holdCurrentAngle() {
        setAngle(getAngleDegrees());
        targetDegrees = getAngleDegrees();
    }

    public void setManual(double stickInput) {
        if (Math.abs(stickInput) >= TurretConstants.MANUAL_DEADBAND) {
            manualOutput = stickInput * manualSpeedLimit.get();
            mode = ControlMode.DUTY_CYCLE;
        } else if (mode == ControlMode.DUTY_CYCLE) {
            holdCurrentAngle();
        }
    }

    @Override
    public void stop() { mode = ControlMode.NEUTRAL; }

    /** The travel bounds, which are themselves live (and frozen while enabled). */
    private double clamp(double deg) {
        double limited = travel.clamp(deg);
        targetClamped = limited != deg;
        return limited;
    }

    public double getAngleDegrees() { return inputs.positionDeg; }
    @Override
    public boolean isConnected() { return inputs.connected; }
    /** True after its motor controller restarted and forgot the position. */
    @Override
    public boolean isZeroLost() { return zero.isLost(); }

    @AutoLogOutput(key = "Turret/TargetDeg")
    public double getTargetDegrees() { return targetDegrees; }

    /**
     * At target means close AND settled (see Arm) - this gates live firing. While
     * the turret follows a target from a moving robot it has to turn, so its speed
     * is compared with how fast the aim itself moves, not with zero. The measured
     * angle is one loop older than the aim, so it is compared with where the aim was
     * then: at 40 degrees per second that is 0.8 degrees, half of what is allowed.
     */
    @AutoLogOutput(key = "Turret/AtTarget")
    public boolean isAtTarget() {
        double aimWhenMeasured = targetDegrees - trackingRate * Constants.LOOP_PERIOD_SECS;
        return inputs.connected // a silent motor keeps its last angle
            && Math.abs(inputs.positionDeg - aimWhenMeasured) <= allowedError.get()
            && Math.abs(inputs.velocityDegPerSec - trackingRate) <= atTargetMaxVelocity.get();
    }
}
