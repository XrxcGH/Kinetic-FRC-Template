package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.ArmConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;
import frc.robot.util.TunableSpec;
import frc.robot.util.ZeroWatch;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a single-jointed pivot arm,
 * one Kraken X60 with Motion Magic and cosine gravity compensation.
 *
 * This is a plain actuator class (no commands). Its behavior is driven by the
 * {@link frc.robot.Superstructure}, which calls the setpoint methods for the
 * current robot state. All hardware access goes through an {@link ArmIO} so the
 * subsystem replays deterministically: {@link #periodic()} reads the logged
 * inputs, then acts only on them.
 *
 * Copy this whole package (ArmIO + ArmIOTalonFX + Arm) for any rotational
 * position mechanism; {@link frc.robot.subsystems.wrist} is a second copy.
 */
public class Arm implements Mechanism {

    private enum ControlMode { POSITION, DUTY_CYCLE, NEUTRAL }

    private final ArmIO io;
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();

    private ControlMode mode = ControlMode.NEUTRAL;
    private final ZeroWatch zero = new ZeroWatch(ArmIO.NAME);
    private double targetDegrees = ArmConstants.START_ANGLE;
    private double manualOutput = 0.0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. Published under /Tuning while the runtime tuning switch is
    // on (an FMS locks them out), clamped to the declared range ON THE ROBOT, and
    // re-applied through the IO on change - the seam that makes on-robot tuning
    // possible without a redeploy. TUNING-PROTOCOL.md is the contract.
    //
    // The group name is the job, not the class: an arm exists to put something
    // somewhere, so it shares a group with the elevator and the wrist. The person
    // adjusting a scoring position needs all three on one screen.
    // ------------------------------------------------------------------
    private static final String GROUP = "Reaching and placing";

    private final LoggedTunableNumber kP = new LoggedTunableNumber(
        TunableSpec.number("Arm/kP", ArmConstants.kP)
            .label("Arm: how hard it pushes to its angle (P)")
            .group(GROUP)
            .unit("volts per rotation of error")
            .range(0.0, 200.0)
            .step(1.0)
            .constant("ArmConstants.kP")
            .describe("How hard the arm pushes when it is not at the angle it was told to "
                    + "hold. Raise it if the arm stops short of its target; lower it if the "
                    + "arm shakes or overshoots.")
            .build());
    private final LoggedTunableNumber kI = new LoggedTunableNumber(
        TunableSpec.number("Arm/kI", ArmConstants.kI)
            .label("Arm: fixes a small permanent error (I)")
            .group(GROUP)
            .unit("volts per rotation of accumulated error")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("ArmConstants.kI")
            .describe("Builds up extra push when the arm settles slightly below its target "
                    + "every single time. Usually leave it at zero and raise the gravity "
                    + "number instead.")
            .build());
    private final LoggedTunableNumber kD = new LoggedTunableNumber(
        TunableSpec.number("Arm/kD", ArmConstants.kD)
            .label("Arm: damping (D)")
            .group(GROUP)
            .unit("volts per rotation/sec of error change")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("ArmConstants.kD")
            .describe("Slows the arm as it closes on the target. Raise it if the arm "
                    + "overshoots and rocks back and forth around the angle.")
            .build());
    private final LoggedTunableNumber kS = new LoggedTunableNumber(
        TunableSpec.number("Arm/kS", ArmConstants.kS)
            .label("Arm: voltage to just start moving")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 2.0)
            .step(0.01)
            .constant("ArmConstants.kS")
            .describe("The push it takes to beat friction and get the arm creeping at all. "
                    + "Raise it until a tiny command actually produces motion.")
            .build());
    private final LoggedTunableNumber kV = new LoggedTunableNumber(
        TunableSpec.number("Arm/kV", Resolved.Arm.kV())
            .label("Arm: voltage per unit of speed")
            .group(GROUP)
            .unit("volts per rotation/sec")
            .range(LiveRanges.min("Arm/kV"), LiveRanges.max("Arm/kV"))
            .step(0.01)
            .constant("ArmConstants.kV")
            .describe("How much voltage it takes to hold a given swing speed. Set this well "
                    + "and the P number only has to trim.")
            .build());
    private final LoggedTunableNumber kG = new LoggedTunableNumber(
        TunableSpec.number("Arm/kG", ArmConstants.kG)
            .label("Arm: voltage to hold its own weight")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 12.0)
            .step(0.05)
            .constant("ArmConstants.kG")
            .describe("Push that cancels gravity, strongest when the arm is horizontal and "
                    + "zero when it points straight up or down. Raise it until the arm holds "
                    + "still on its own. It only means anything if the angles are measured "
                    + "from horizontal - see ArmConstants.COSINE_OFFSET_DEG. The upper bound "
                    + "is the battery: nothing above 12 volts is a gain.")
            .build());

    private final LoggedTunableNumber maxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Arm/MaxVelocity", Resolved.Arm.maxVelocity())
            .label("Arm: top swing speed")
            .group(GROUP)
            .unit("degrees per second")
            .range(LiveRanges.min("Arm/MaxVelocity"), LiveRanges.max("Arm/MaxVelocity"))
            .step(10.0)
            .constant("ArmConstants.MAX_VELOCITY")
            .describe("How fast the arm is allowed to swing between angles. 360 is one full "
                    + "turn per second, which is faster than most arms should ever move.")
            .build());
    private final LoggedTunableNumber maxAcceleration = new LoggedTunableNumber(
        TunableSpec.number("Arm/MaxAcceleration", Resolved.Arm.maxAcceleration())
            .label("Arm: how briskly it gets up to speed")
            .group(GROUP)
            .unit("degrees per second squared")
            .range(LiveRanges.min("Arm/MaxAcceleration"), LiveRanges.max("Arm/MaxAcceleration"))
            .step(20.0)
            .constant("ArmConstants.MAX_ACCELERATION")
            .describe("How hard the arm is allowed to start and stop. Lower it first if the "
                    + "robot rocks when the arm moves, or if a game piece gets flung out.")
            .build());
    private final LoggedTunableNumber profileTolerance = new LoggedTunableNumber(
        TunableSpec.number("Arm/ProfileTolerance", ArmConstants.MAXMOTION_PROFILE_TOLERANCE)
            .label("Arm: NEO profile lag allowance")
            .group(GROUP)
            .unit("degrees")
            .range(2.0, 90.0)
            .step(1.0)
            .constant("ArmConstants.MAXMOTION_PROFILE_TOLERANCE")
            .describe("NEO motors only, and it does nothing on a Kraken. How far behind plan "
                    + "the arm may fall before the plan is redrawn. Keep it LOOSE: too SMALL "
                    + "a value makes a NEO arm move in slow motion.")
            .build());

    private final LoggedTunableNumber allowedError = new LoggedTunableNumber(
        TunableSpec.number("Arm/AllowedError", ArmConstants.ALLOWED_ERROR)
            .label("Arm: how close counts as arrived")
            .group(GROUP)
            .unit("degrees")
            .range(0.25, 10.0)
            .step(0.25)
            .constant("ArmConstants.ALLOWED_ERROR")
            .describe("How near its target angle the arm must be before the robot calls "
                    + "itself ready. Too big and the robot scores while the arm is still "
                    + "visibly off.")
            .build());
    private final LoggedTunableNumber atTargetMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Arm/AtTargetMaxVelocity", ArmConstants.AT_TARGET_MAX_VELOCITY)
            .label("Arm: how slow counts as stopped")
            .group(GROUP)
            .unit("degrees per second")
            .range(1.0, 90.0)
            .step(1.0)
            .constant("ArmConstants.AT_TARGET_MAX_VELOCITY")
            .describe("The arm must also be moving slower than this to count as arrived. "
                    + "Lower it if \"ready\" flickers on while the arm is still swinging "
                    + "through its target.")
            .build());
    private final LoggedTunableNumber manualSpeedLimit = new LoggedTunableNumber(
        TunableSpec.number("Arm/ManualSpeedLimit", ArmConstants.MANUAL_SPEED_LIMIT)
            .label("Arm: manual stick speed cap")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.02, 0.5)
            .step(0.01)
            .constant("ArmConstants.MANUAL_SPEED_LIMIT")
            .describe("The most power the operator's stick can send when driving the arm by "
                    + "hand. Keep it low: hand control has no profile and no gravity help.")
            .build());

    // Preset angles, bounded by the SHIPPED travel (see Elevator for why the
    // bound is the shipped travel rather than the live soft limits).
    private final LoggedTunableNumber stowedAngle = presetAngle(
        "Arm/StowedAngle", ArmConstants.Preset.STOWED, "stowed",
        "Where the arm sits while the robot is just driving around.");
    private final LoggedTunableNumber intakeAngle = presetAngle(
        "Arm/IntakeAngle", ArmConstants.Preset.INTAKE, "pick-up",
        "Nothing in this template uses it yet: the arm stays stowed while "
            + "the intake runs. For a robot whose arm collects the game piece.");
    private final LoggedTunableNumber scoreAngle = presetAngle(
        "Arm/ScoreAngle", ArmConstants.Preset.SCORE, "scoring",
        "The angle the arm holds while placing a game piece.");

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Arm/SupplyCurrentLimit", Resolved.Arm.supplyCurrentLimit())
            .label("Arm: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Arm/SupplyCurrentLimit"), LiveRanges.max("Arm/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ArmConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Arm/SupplyCurrentLimit",
                    "How much current the arm may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Arm/StatorCurrentLimit", Resolved.Arm.statorCurrentLimit())
            .label("Arm: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Arm/StatorCurrentLimit"), LiveRanges.max("Arm/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ArmConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Arm/StatorCurrentLimit",
                    "The limit that protects the motor and gearbox when the arm runs into "
                    + "its hard stop. Lower it if the motor gets hot; raise it only if the "
                    + "arm cannot lift itself. Takes effect the next time the robot is "
                    + "disabled."))
            .build());
    private final LoggedTunableNumber minAngle = new LoggedTunableNumber(
        TunableSpec.number("Arm/MinAngle", ArmConstants.MIN_ANGLE)
            .label("Arm: lowest angle it may reach")
            .group(GROUP)
            .unit("degrees")
            .range(-90.0, 90.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ArmConstants.MIN_ANGLE")
            .describe("The software hard stop at the bottom of the arm's travel. Takes effect "
                    + "the next time the robot is disabled.")
            .build());
    private final LoggedTunableNumber maxAngle = new LoggedTunableNumber(
        TunableSpec.number("Arm/MaxAngle", ArmConstants.MAX_ANGLE)
            .label("Arm: highest angle it may reach")
            .group(GROUP)
            .unit("degrees")
            .range(0.0, 270.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("ArmConstants.MAX_ANGLE")
            .describe("The software hard stop at the top of the arm's travel. Check the arm "
                    + "physically clears everything before you raise it. Takes effect the "
                    + "next time the robot is disabled.")
            .build());
    private final TravelLimits travel = new TravelLimits("Arm", minAngle, maxAngle);

    /** One preset angle, bounded by the shipped travel. */
    private static LoggedTunableNumber presetAngle(
            String key, ArmConstants.Preset preset, String name, String description) {
        return new LoggedTunableNumber(
            TunableSpec.number(key, preset.degrees())
                .label("Arm: " + name + " angle")
                .group(GROUP)
                .unit("degrees")
                .range(ArmConstants.MIN_ANGLE, ArmConstants.MAX_ANGLE)
                .step(0.5)
                .unsafeWhileEnabled() // the state machine asks for it every loop, so an edit would move it
                .constant("ArmConstants.Preset." + preset.name())
                .describe(description)
                .build());
    }

    public Arm(ArmIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Arm"; }
    @Override public void holdStill() { holdCurrentAngle(); }

    /** Reads logged inputs and re-applies the current setpoint. Call once per loop. */
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        inputs.readTimeSec = Timer.getFPGATimestamp();
        Logger.processInputs("Arm", inputs);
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
        // Declared unsafeWhileEnabled, so these two only ever report a change
        // while the robot is DISABLED; the edit is held until then. Re-applying a
        // config does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        if (travel.hasChanged()) {
            io.setSoftLimits(travel.min(), travel.max());
            // Pull the standing target back into the new travel, or the arm would
            // keep asking for an angle the controller now refuses and never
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

    // ------------------------------------------------------------------
    // Setpoints (called by the Superstructure)
    // ------------------------------------------------------------------
    /** Swing to a named angle. The angles themselves are live-tunable. */
    public void setGoal(ArmConstants.Preset preset) {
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

    /** Duty-cycle control from a stick; captures/holds the angle on release. */
    public void setManual(double stickInput) {
        if (Math.abs(stickInput) >= ArmConstants.MANUAL_DEADBAND) {
            manualOutput = stickInput * manualSpeedLimit.get();
            mode = ControlMode.DUTY_CYCLE;
        } else if (mode == ControlMode.DUTY_CYCLE) {
            holdCurrentAngle();
        }
    }

    @Override
    public void stop() { mode = ControlMode.NEUTRAL; }

    // ------------------------------------------------------------------
    // State getters (read logged inputs -> replay-deterministic)
    // ------------------------------------------------------------------
    public double getAngleDegrees() { return inputs.positionDeg; }
    public double getCurrent() { return inputs.supplyCurrentAmps; }
    @Override
    public boolean isConnected() { return inputs.connected; }
    /** Call this when a sensor says that the arm is at START_ANGLE (Sensors.java, entry 2). */
    public void resetEncoder() {
        io.resetPosition(ArmConstants.START_ANGLE);
        targetDegrees = ArmConstants.START_ANGLE;
        zero.zeroed();
    }

    /** True after its motor controller restarted and forgot the position. */
    @Override
    public boolean isZeroLost() { return zero.isLost(); }

    @AutoLogOutput(key = "Arm/TargetDeg")
    public double getTargetDegrees() { return targetDegrees; }

    /** At target means close AND slow - without the velocity term this latches
     *  true while swinging through the target mid-profile. */
    @AutoLogOutput(key = "Arm/AtTarget")
    public boolean isAtTarget() {
        return inputs.connected // a silent motor keeps its last angle
            && Math.abs(inputs.positionDeg - targetDegrees) <= allowedError.get()
            && Math.abs(inputs.velocityDegPerSec) <= atTargetMaxVelocity.get();
    }
}
