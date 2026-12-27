package frc.robot.subsystems.climber;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.ClimberConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;
import frc.robot.util.TunableSpec;
import frc.robot.util.ZeroWatch;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): an endgame climber winch,
 * one Kraken X60 in brake mode with a position axis measured in MECHANISM
 * ROTATIONS and soft limits so it cannot over-travel.
 */
public class Climber implements Mechanism {

    private enum ControlMode { POSITION, DUTY_CYCLE, NEUTRAL }

    private final ClimberIO io;
    private final ClimberIOInputsAutoLogged inputs = new ClimberIOInputsAutoLogged();

    private ControlMode mode = ControlMode.NEUTRAL;
    private final ZeroWatch zero = new ZeroWatch(ClimberIO.NAME);
    private double targetRotations = 0.0;
    private double manualOutput = 0.0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. See TUNING-PROTOCOL.md for the contract and Arm.java for
    // the pattern.
    //
    // A climb is made of two numbers - how far the hooks go up and how far they
    // pull down - and both of them change with the field, sometimes between
    // matches. They are measured in MECHANISM ROTATIONS of the winch rather than
    // inches, because that is the only thing the encoder can honestly report
    // without knowing your spool diameter. Count turns, do not guess heights.
    //
    // NOT here: GEAR_RATIO, MOTOR_ID, INVERTED. See the comments beside them in
    // ClimberConstants.
    // ------------------------------------------------------------------
    private static final String GROUP = "Climbing";

    private final LoggedTunableNumber kP = new LoggedTunableNumber(
        TunableSpec.number("Climber/kP", ClimberConstants.kP)
            .label("Climber: how hard it holds its position (P)")
            .group(GROUP)
            .unit("volts per mechanism rotation of error")
            .range(0.0, 100.0)
            .step(0.5)
            .constant("ClimberConstants.kP")
            .describe("How hard the winch pulls when it is not where it was told to be. "
                    + "Raise it if the robot sags back down after climbing; lower it if the "
                    + "winch judders while holding.")
            .build());
    private final LoggedTunableNumber kI = new LoggedTunableNumber(
        TunableSpec.number("Climber/kI", ClimberConstants.kI)
            .label("Climber: fixes a small permanent error (I)")
            .group(GROUP)
            .unit("volts per mechanism rotation of accumulated error")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("ClimberConstants.kI")
            .describe("Builds up extra pull when the winch settles a little short every time. "
                    + "Usually leave it at zero: a climber under load is already pulling as "
                    + "hard as its current limit allows.")
            .build());
    private final LoggedTunableNumber kD = new LoggedTunableNumber(
        TunableSpec.number("Climber/kD", ClimberConstants.kD)
            .label("Climber: damping (D)")
            .group(GROUP)
            .unit("volts per mechanism rotation/sec of error change")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("ClimberConstants.kD")
            .describe("Slows the winch as it arrives. Raise it if the robot bounces on the "
                    + "rope at the end of a climb.")
            .build());

    // The three positions a climb is made of, bounded by the SHIPPED travel (see
    // Elevator for why the bound is the shipped travel and not the live soft
    // limits).
    private final LoggedTunableNumber retractedPosition = presetPosition(
        "Climber/RetractedPosition", ClimberConstants.RETRACTED, "stowed", "RETRACTED",
        "Where the winch sits before the climb, fully wound in. No button drives it there; the "
            + "robot only warns before a match when it is somewhere else. Usually zero, because that is "
            + "where the encoder is zeroed at boot.");
    private final LoggedTunableNumber extendedPosition = presetPosition(
        "Climber/ExtendedPosition", ClimberConstants.EXTENDED, "reach-up", "EXTENDED",
        "How far the winch pays out to get the hooks up onto the bar. Too little and the hooks "
            + "do not reach; too much and the rope goes slack.");
    private final LoggedTunableNumber climbedPosition = presetPosition(
        "Climber/ClimbedPosition", ClimberConstants.CLIMBED, "pulled-up", "CLIMBED",
        "How far the winch pulls back in to lift the robot. Lower it to hang higher; raise it "
            + "if the robot is being pulled up harder than it needs to be.");

    private final LoggedTunableNumber allowedError = new LoggedTunableNumber(
        TunableSpec.number("Climber/AllowedError", ClimberConstants.ALLOWED_ERROR)
            .label("Climber: how close counts as arrived")
            .group(GROUP)
            .unit("mechanism rotations")
            .range(0.05, 3.0)
            .step(0.05)
            .constant("ClimberConstants.ALLOWED_ERROR")
            .describe("How near its target the winch must be before the robot calls the step "
                    + "done. Under half a turn of the winch is usually plenty.")
            .build());
    private final LoggedTunableNumber atTargetMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Climber/AtTargetMaxVelocity", ClimberConstants.AT_TARGET_MAX_VELOCITY)
            .label("Climber: how slow counts as stopped")
            .group(GROUP)
            .unit("mechanism rotations per second")
            .range(0.05, 5.0)
            .step(0.05)
            .constant("ClimberConstants.AT_TARGET_MAX_VELOCITY")
            .describe("The winch must also be turning slower than this to count as arrived. "
                    + "Lower it if the robot calls the climb finished while it is still "
                    + "rising.")
            .build());
    private final LoggedTunableNumber manualSpeedLimit = new LoggedTunableNumber(
        TunableSpec.number("Climber/ManualSpeedLimit", ClimberConstants.MANUAL_SPEED_LIMIT)
            .label("Climber: manual stick speed cap")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.05, 1.0)
            .step(0.05)
            .constant("ClimberConstants.MANUAL_SPEED_LIMIT")
            .describe("Nothing in this template uses it yet: no stick drives the climber. "
                    + "The most power a stick may send when winching by hand. "
                    + "This one is allowed to go high, because a hand-driven climb at the "
                    + "buzzer is exactly when the full motor is wanted.")
            .build());

    // ---- Frozen while the robot is enabled ----
    // The freeze matters more on this mechanism than on any other: "enabled" is
    // precisely when the robot is hanging off it, and a current or travel limit
    // that moved under a hanging robot is a robot on the floor.
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Climber/SupplyCurrentLimit", Resolved.Climber.supplyCurrentLimit())
            .label("Climber: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Climber/SupplyCurrentLimit"), LiveRanges.max("Climber/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ClimberConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Climber/SupplyCurrentLimit",
                    "How much current the winch may draw from the battery. A climb pulls "
                    + "hard, so this is set higher than most mechanisms. Takes effect the next "
                    + "time the robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Climber/StatorCurrentLimit", Resolved.Climber.statorCurrentLimit())
            .label("Climber: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Climber/StatorCurrentLimit"), LiveRanges.max("Climber/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ClimberConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Climber/StatorCurrentLimit",
                    "The limit that decides how hard the winch can pull. A robot hanging off "
                    + "the bar is a nearly stalled motor, so this is the number that has to be "
                    + "big enough to lift the robot and small enough not to cook the motor "
                    + "doing it. Takes effect the next time the robot is disabled."))
            .build());
    private final LoggedTunableNumber minPosition = new LoggedTunableNumber(
        TunableSpec.number("Climber/MinPosition", ClimberConstants.MIN_POSITION)
            .label("Climber: furthest it may wind in")
            .group(GROUP)
            .unit("mechanism rotations")
            .range(-2.0, 5.0)
            .step(0.25)
            .unsafeWhileEnabled()
            .constant("ClimberConstants.MIN_POSITION")
            .describe("The software stop that keeps the winch from winding past the end of the "
                    + "rope. Takes effect the next time the robot is disabled.")
            .build());
    private final LoggedTunableNumber maxPosition = new LoggedTunableNumber(
        TunableSpec.number("Climber/MaxPosition", ClimberConstants.MAX_POSITION)
            .label("Climber: furthest it may pay out")
            .group(GROUP)
            .unit("mechanism rotations")
            .range(1.0, 60.0)
            .step(0.25)
            .unsafeWhileEnabled()
            .constant("ClimberConstants.MAX_POSITION")
            .describe("The software stop at the other end, which keeps the winch from unwinding "
                    + "the rope completely and re-spooling it backwards. Takes effect the next "
                    + "time the robot is disabled.")
            .build());
    private final TravelLimits travel = new TravelLimits("Climber", minPosition, maxPosition);

    /** One climb position, bounded by the shipped travel. */
    private static LoggedTunableNumber presetPosition(
            String key, double shipped, String name, String constantName, String description) {
        return new LoggedTunableNumber(
            TunableSpec.number(key, shipped)
                .label("Climber: " + name + " position")
                .group(GROUP)
                .unit("mechanism rotations")
                .range(ClimberConstants.MIN_POSITION, ClimberConstants.MAX_POSITION)
                .step(0.25)
                .unsafeWhileEnabled() // the state machine asks for it every loop, so an edit would move it
                .constant("ClimberConstants." + constantName)
                .describe(description)
                .build());
    }

    public Climber(ClimberIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Climber"; }
    @Override public void holdStill() { holdCurrentPosition(); }
    @Override public boolean isNearStowed() { return true; } // HOLD and IDLE leave it, so Dashboard has its own alert

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        inputs.readTimeSec = Timer.getFPGATimestamp();
        Logger.processInputs("Climber", inputs);
        zero.update(inputs.connected, inputs.restarted, inputs.noZeroAtBoot, inputs.positionRotations,
            inputs.velocityRps, travel.length(), inputs.readTimeSec);

        // Non-short-circuit OR so every tunable's change edge is consumed each loop.
        // A SPARK that lost power has forgotten the live values, so "restarted" sends them all again.
        if (kP.hasChanged() | kI.hasChanged() | kD.hasChanged() | inputs.restarted) {
            io.setGains(kP.get(), kI.get(), kD.get());
        }
        // Declared unsafeWhileEnabled, so these only ever report a change while
        // the robot is DISABLED; the edit is held until then. Re-applying a config
        // does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        if (travel.hasChanged()) {
            io.setSoftLimits(travel.min(), travel.max());
            // Pull the standing target back into the new travel, or the winch
            // would keep asking for a position the controller now refuses and
            // never report "at target" again.
            targetRotations = clampToTravel(targetRotations);
        } else if (inputs.restarted) {
            io.setSoftLimits(travel.min(), travel.max());
        }

        switch (zero.isLost() ? ControlMode.NEUTRAL : mode) {
            case POSITION: io.setPosition(targetRotations); break;
            case DUTY_CYCLE: io.setDutyCycle(manualOutput); break;
            case NEUTRAL: io.setNeutral(); break;
        }
    }

    public void extend() { setPosition(extendedPosition.get()); }
    public void climb() { setPosition(climbedPosition.get()); }
    public void retractFully() { setPosition(retractedPosition.get()); }

    public void setPosition(double rotations) {
        targetRotations = clampToTravel(rotations);
        mode = ControlMode.POSITION;
    }

    /** The travel bounds, which are themselves live (and frozen while enabled). */
    private double clampToTravel(double rotations) {
        return travel.clamp(rotations);
    }

    /** Holds exactly here, also when it was pushed past a soft limit by hand: holding must not move it. */
    public void holdCurrentPosition() {
        targetRotations = getPositionRotations();
        mode = ControlMode.POSITION;
    }

    /** True when it is about as far in as after a climb (within a tenth of its travel), or farther. */
    public boolean isRetracted() {
        return getPositionRotations() <= Math.max(retractedPosition.get(), climbedPosition.get()) + 0.1 * travel.length();
    }

    public void setManual(double stickInput) {
        if (Math.abs(stickInput) >= ClimberConstants.MANUAL_DEADBAND) {
            manualOutput = stickInput * manualSpeedLimit.get();
            mode = ControlMode.DUTY_CYCLE;
        } else if (mode == ControlMode.DUTY_CYCLE) {
            holdCurrentPosition();
        }
    }

    @Override
    public void stop() { mode = ControlMode.NEUTRAL; }

    public double getPositionRotations() { return inputs.positionRotations; }
    @Override
    public boolean isConnected() { return inputs.connected; }
    /** True after its motor controller restarted and forgot the position. */
    @Override
    public boolean isZeroLost() { return zero.isLost(); }

    @AutoLogOutput(key = "Climber/TargetRotations")
    public double getTargetRotations() { return targetRotations; }

    /** At target means close AND slow (see Arm). */
    @AutoLogOutput(key = "Climber/AtTarget")
    public boolean isAtTarget() {
        return Math.abs(inputs.positionRotations - targetRotations) <= allowedError.get()
            && Math.abs(inputs.velocityRps) <= atTargetMaxVelocity.get();
    }
}
