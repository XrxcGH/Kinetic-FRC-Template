package frc.robot.subsystems.wrist;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.WristConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;
import frc.robot.util.TunableSpec;
import frc.robot.util.ZeroWatch;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): the end-effector pitch
 * joint, one Kraken X60 with Motion Magic + cosine gravity. Mechanically the
 * same control problem as {@link frc.robot.subsystems.arm.Arm} - coordinating an
 * arm and wrist together is a good {@link frc.robot.Superstructure} example.
 */
public class Wrist implements Mechanism {

    private enum ControlMode { POSITION, DUTY_CYCLE, NEUTRAL }

    private final WristIO io;
    private final WristIOInputsAutoLogged inputs = new WristIOInputsAutoLogged();

    private ControlMode mode = ControlMode.NEUTRAL;
    private final ZeroWatch zero = new ZeroWatch(WristIO.NAME);
    private double targetDegrees = WristConstants.START_ANGLE;
    private double manualOutput = 0.0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. Same pattern and the same contract as the Arm, because it is
    // the same control problem: see Arm.java and TUNING-PROTOCOL.md.
    //
    // The group is shared with the elevator and the arm on purpose. Nobody
    // adjusts a wrist angle in isolation - the wrist angle that works is the one
    // that works at the arm angle and elevator height beside it, so all three
    // belong on one screen.
    //
    // NOT here: GEAR_RATIO, START_ANGLE, COSINE_OFFSET_DEG, MOTOR_ID, INVERTED.
    // START_ANGLE is the wrist's mechanism ZERO, so it defines what every other
    // angle in this file means. See the comments beside them in WristConstants.
    // ------------------------------------------------------------------
    private static final String GROUP = "Reaching and placing";

    private final LoggedTunableNumber kP = new LoggedTunableNumber(
        TunableSpec.number("Wrist/kP", WristConstants.kP)
            .label("Wrist: how hard it pushes to its angle (P)")
            .group(GROUP)
            .unit("volts per rotation of error")
            .range(0.0, 200.0)
            .step(1.0)
            .constant("WristConstants.kP")
            .describe("How hard the wrist pushes when it is not at the angle it was told to "
                    + "hold. Raise it if the wrist stops short; lower it if the wrist shakes "
                    + "or overshoots.")
            .build());
    private final LoggedTunableNumber kI = new LoggedTunableNumber(
        TunableSpec.number("Wrist/kI", WristConstants.kI)
            .label("Wrist: fixes a small permanent error (I)")
            .group(GROUP)
            .unit("volts per rotation of accumulated error")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("WristConstants.kI")
            .describe("Builds up extra push when the wrist settles slightly below its target "
                    + "every single time. Usually leave it at zero and raise the gravity "
                    + "number instead.")
            .build());
    private final LoggedTunableNumber kD = new LoggedTunableNumber(
        TunableSpec.number("Wrist/kD", WristConstants.kD)
            .label("Wrist: damping (D)")
            .group(GROUP)
            .unit("volts per rotation/sec of error change")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("WristConstants.kD")
            .describe("Slows the wrist as it closes on the target. Raise it if the wrist "
                    + "overshoots and rocks back and forth around the angle.")
            .build());
    private final LoggedTunableNumber kS = new LoggedTunableNumber(
        TunableSpec.number("Wrist/kS", WristConstants.kS)
            .label("Wrist: voltage to just start moving")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 2.0)
            .step(0.01)
            .constant("WristConstants.kS")
            .describe("The push it takes to beat friction and get the wrist creeping at all. "
                    + "Raise it until a tiny command actually produces motion.")
            .build());
    private final LoggedTunableNumber kV = new LoggedTunableNumber(
        TunableSpec.number("Wrist/kV", Resolved.Wrist.kV())
            .label("Wrist: voltage per unit of speed")
            .group(GROUP)
            .unit("volts per rotation/sec")
            .range(LiveRanges.min("Wrist/kV"), LiveRanges.max("Wrist/kV"))
            .step(0.01)
            .constant("WristConstants.kV")
            .describe("How much voltage it takes to hold a given pitch speed. Set this well "
                    + "and the P number only has to trim.")
            .build());
    private final LoggedTunableNumber kG = new LoggedTunableNumber(
        TunableSpec.number("Wrist/kG", WristConstants.kG)
            .label("Wrist: voltage to hold its own weight")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 12.0)
            .step(0.05)
            .constant("WristConstants.kG")
            .describe("Push that cancels gravity on the wrist and whatever it is holding, "
                    + "strongest when the wrist is horizontal. Raise it until the wrist holds "
                    + "still on its own. It only means anything if the angles are measured "
                    + "from horizontal - see WristConstants.COSINE_OFFSET_DEG. The upper bound "
                    + "is the battery: nothing above 12 volts is a gain.")
            .build());

    private final LoggedTunableNumber maxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Wrist/MaxVelocity", Resolved.Wrist.maxVelocity())
            .label("Wrist: top pitch speed")
            .group(GROUP)
            .unit("degrees per second")
            .range(LiveRanges.min("Wrist/MaxVelocity"), LiveRanges.max("Wrist/MaxVelocity"))
            .step(10.0)
            .constant("WristConstants.MAX_VELOCITY")
            .describe("How fast the wrist is allowed to pitch between angles. A wrist carries "
                    + "much less than an arm, so it can usually be quicker.")
            .build());
    private final LoggedTunableNumber maxAcceleration = new LoggedTunableNumber(
        TunableSpec.number("Wrist/MaxAcceleration", Resolved.Wrist.maxAcceleration())
            .label("Wrist: how briskly it gets up to speed")
            .group(GROUP)
            .unit("degrees per second squared")
            .range(LiveRanges.min("Wrist/MaxAcceleration"), LiveRanges.max("Wrist/MaxAcceleration"))
            .step(20.0)
            .constant("WristConstants.MAX_ACCELERATION")
            .describe("How hard the wrist is allowed to start and stop. Lower it first if a "
                    + "game piece gets flicked out of the end effector when the wrist moves.")
            .build());
    private final LoggedTunableNumber profileTolerance = new LoggedTunableNumber(
        TunableSpec.number("Wrist/ProfileTolerance", WristConstants.MAXMOTION_PROFILE_TOLERANCE)
            .label("Wrist: NEO profile lag allowance")
            .group(GROUP)
            .unit("degrees")
            .range(2.0, 90.0)
            .step(1.0)
            .constant("WristConstants.MAXMOTION_PROFILE_TOLERANCE")
            .describe("NEO motors only, and it does nothing on a Kraken. How far behind plan "
                    + "the wrist may fall before the plan is redrawn. Keep it LOOSE: too SMALL "
                    + "a value makes a NEO wrist move in slow motion.")
            .build());

    private final LoggedTunableNumber allowedError = new LoggedTunableNumber(
        TunableSpec.number("Wrist/AllowedError", WristConstants.ALLOWED_ERROR)
            .label("Wrist: how close counts as arrived")
            .group(GROUP)
            .unit("degrees")
            .range(0.25, 10.0)
            .step(0.25)
            .constant("WristConstants.ALLOWED_ERROR")
            .describe("How near its target angle the wrist must be before the robot calls "
                    + "itself ready. Too big and the robot scores while the wrist is still "
                    + "visibly off.")
            .build());
    private final LoggedTunableNumber atTargetMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Wrist/AtTargetMaxVelocity", WristConstants.AT_TARGET_MAX_VELOCITY)
            .label("Wrist: how slow counts as stopped")
            .group(GROUP)
            .unit("degrees per second")
            .range(1.0, 90.0)
            .step(1.0)
            .constant("WristConstants.AT_TARGET_MAX_VELOCITY")
            .describe("The wrist must also be moving slower than this to count as arrived. "
                    + "Lower it if \"ready\" flickers on while the wrist is still swinging "
                    + "through its target.")
            .build());
    private final LoggedTunableNumber manualSpeedLimit = new LoggedTunableNumber(
        TunableSpec.number("Wrist/ManualSpeedLimit", WristConstants.MANUAL_SPEED_LIMIT)
            .label("Wrist: manual stick speed cap")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.02, 0.5)
            .step(0.01)
            .constant("WristConstants.MANUAL_SPEED_LIMIT")
            .describe("Nothing in this template uses it yet: no stick drives the wrist. "
                    + "The most power a stick may send when driving the wrist by "
                    + "hand. Keep it low: hand control has no profile and no gravity help.")
            .build());

    // Preset angles, bounded by the SHIPPED travel (see Elevator for why the
    // bound is the shipped travel rather than the live soft limits).
    private final LoggedTunableNumber stowedAngle = presetAngle(
        "Wrist/StowedAngle", WristConstants.Preset.STOWED, "stowed",
        "Where the wrist sits while the robot is just driving around.");
    private final LoggedTunableNumber intakeAngle = presetAngle(
        "Wrist/IntakeAngle", WristConstants.Preset.INTAKE, "pick-up",
        "Nothing in this template uses it yet: the wrist stays stowed while "
            + "the intake runs. For a robot whose wrist collects the game piece.");
    private final LoggedTunableNumber scoreAngle = presetAngle(
        "Wrist/ScoreAngle", WristConstants.Preset.SCORE, "scoring",
        "The angle the wrist holds while placing a game piece. This and the arm's scoring "
            + "angle are usually adjusted together.");

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Wrist/SupplyCurrentLimit", Resolved.Wrist.supplyCurrentLimit())
            .label("Wrist: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Wrist/SupplyCurrentLimit"), LiveRanges.max("Wrist/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("WristConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Wrist/SupplyCurrentLimit",
                    "How much current the wrist may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Wrist/StatorCurrentLimit", Resolved.Wrist.statorCurrentLimit())
            .label("Wrist: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Wrist/StatorCurrentLimit"), LiveRanges.max("Wrist/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("WristConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Wrist/StatorCurrentLimit",
                    "The limit that protects the motor and gearbox when the wrist runs into "
                    + "its hard stop. Lower it if the motor gets hot; raise it only if the "
                    + "wrist cannot hold a game piece up. Takes effect the next time the robot "
                    + "is disabled."))
            .build());
    private final LoggedTunableNumber minAngle = new LoggedTunableNumber(
        TunableSpec.number("Wrist/MinAngle", WristConstants.MIN_ANGLE)
            .label("Wrist: lowest angle it may reach")
            .group(GROUP)
            .unit("degrees")
            .range(-180.0, 0.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("WristConstants.MIN_ANGLE")
            .describe("The software hard stop at one end of the wrist's travel. Check the "
                    + "wrist physically clears the arm and the frame before you widen it. "
                    + "Takes effect the next time the robot is disabled.")
            .build());
    private final LoggedTunableNumber maxAngle = new LoggedTunableNumber(
        TunableSpec.number("Wrist/MaxAngle", WristConstants.MAX_ANGLE)
            .label("Wrist: highest angle it may reach")
            .group(GROUP)
            .unit("degrees")
            .range(0.0, 180.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("WristConstants.MAX_ANGLE")
            .describe("The software hard stop at the other end. Same warning as the one "
                    + "above. Takes effect the next time the robot is disabled.")
            .build());
    private final TravelLimits travel = new TravelLimits("Wrist", minAngle, maxAngle);

    /** One preset angle, bounded by the shipped travel. */
    private static LoggedTunableNumber presetAngle(
            String key, WristConstants.Preset preset, String name, String description) {
        return new LoggedTunableNumber(
            TunableSpec.number(key, preset.degrees())
                .label("Wrist: " + name + " angle")
                .group(GROUP)
                .unit("degrees")
                .range(WristConstants.MIN_ANGLE, WristConstants.MAX_ANGLE)
                .step(0.5)
                .unsafeWhileEnabled() // the state machine asks for it every loop, so an edit would move it
                .constant("WristConstants.Preset." + preset.name())
                .describe(description)
                .build());
    }

    public Wrist(WristIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Wrist"; }
    @Override public void holdStill() { holdCurrentAngle(); }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        inputs.readTimeSec = Timer.getFPGATimestamp();
        Logger.processInputs("Wrist", inputs);
        zero.update(inputs.connected, inputs.restarted, inputs.noZeroAtBoot, inputs.positionDeg,
            inputs.velocityDegPerSec, travel.length(), inputs.readTimeSec);

        // Non-short-circuit OR so every tunable's change edge is consumed each loop.
        // A SPARK that lost power has forgotten the live values, so "restarted" sends them all again.
        if (kP.hasChanged() | kI.hasChanged() | kD.hasChanged()
                | kS.hasChanged() | kV.hasChanged() | kG.hasChanged() | inputs.restarted) {
            io.setGains(kP.get(), kI.get(), kD.get(), kS.get(), kV.get(), kG.get());
        }
        if (maxVelocity.hasChanged() | maxAcceleration.hasChanged() | inputs.restarted) {
            io.setMotionProfile(maxVelocity.get(), maxAcceleration.get());
        }
        if (profileTolerance.hasChanged() | inputs.restarted) {
            io.setProfileTolerance(profileTolerance.get());
        }
        // Declared unsafeWhileEnabled, so these only ever report a change while
        // the robot is DISABLED; the edit is held until then. Re-applying a config
        // does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        if (travel.hasChanged()) {
            io.setSoftLimits(travel.min(), travel.max());
            // Pull the standing target back into the new travel, or the wrist
            // would keep asking for an angle the controller now refuses and never
            // report "at target" again.
            targetDegrees = clampToTravel(targetDegrees);
        } else if (inputs.restarted) {
            io.setSoftLimits(travel.min(), travel.max());
        }

        switch (zero.isLost() ? ControlMode.NEUTRAL : mode) {
            case POSITION: io.setAngle(targetDegrees); break;
            case DUTY_CYCLE: io.setDutyCycle(manualOutput); break;
            case NEUTRAL: io.setNeutral(); break;
        }
    }

    /** Pitch to a named angle. The angles themselves are live-tunable. */
    public void setGoal(WristConstants.Preset preset) {
        switch (preset) {
            case STOWED: setAngle(stowedAngle.get()); break;
            case INTAKE: setAngle(intakeAngle.get()); break;
            case SCORE: setAngle(scoreAngle.get()); break;
        }
    }

    public void setAngle(double degrees) {
        targetDegrees = clampToTravel(degrees);
        mode = ControlMode.POSITION;
    }

    /** The travel bounds, which are themselves live (and frozen while enabled). */
    private double clampToTravel(double degrees) {
        return travel.clamp(degrees);
    }

    /** Holds exactly here, also when it was pushed past a soft limit by hand: holding must not move it. */
    public void holdCurrentAngle() {
        targetDegrees = getAngleDegrees();
        mode = ControlMode.POSITION;
    }

    /** True within a tenth of its travel from the stowed position. */
    @Override
    public boolean isNearStowed() {
        return Math.abs(getAngleDegrees() - stowedAngle.get()) <= 0.1 * travel.length();
    }

    public void setManual(double stickInput) {
        if (Math.abs(stickInput) >= WristConstants.MANUAL_DEADBAND) {
            manualOutput = stickInput * manualSpeedLimit.get();
            mode = ControlMode.DUTY_CYCLE;
        } else if (mode == ControlMode.DUTY_CYCLE) {
            holdCurrentAngle();
        }
    }

    @Override
    public void stop() { mode = ControlMode.NEUTRAL; }

    public double getAngleDegrees() { return inputs.positionDeg; }
    @Override
    public boolean isConnected() { return inputs.connected; }
    /** Call this when a sensor says that the wrist is at START_ANGLE (Sensors.java, entry 2). */
    public void resetEncoder() {
        io.resetPosition(WristConstants.START_ANGLE);
        targetDegrees = WristConstants.START_ANGLE;
        zero.zeroed();
    }

    /** True after its motor controller restarted and forgot the position. */
    @Override
    public boolean isZeroLost() { return zero.isLost(); }

    @AutoLogOutput(key = "Wrist/TargetDeg")
    public double getTargetDegrees() { return targetDegrees; }

    /** At target means close AND slow (see Arm). */
    @AutoLogOutput(key = "Wrist/AtTarget")
    public boolean isAtTarget() {
        return inputs.connected // a silent motor keeps its last angle
            && Math.abs(inputs.positionDeg - targetDegrees) <= allowedError.get()
            && Math.abs(inputs.velocityDegPerSec) <= atTargetMaxVelocity.get();
    }
}
