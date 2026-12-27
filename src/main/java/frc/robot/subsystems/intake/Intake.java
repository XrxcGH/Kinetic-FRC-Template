package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.IntakeConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;
import frc.robot.util.TunableSpec;
import frc.robot.util.ZeroWatch;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a deploy-and-roll intake, a
 * Motion Magic pivot plus a duty-cycle roller (both Kraken X60). Game-piece
 * detection is NOT owned here - wire a sensor from the {@link frc.robot.Sensors}
 * catalog into the {@link frc.robot.Superstructure}.
 */
public class Intake implements Mechanism {

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

    private boolean pivotActive = false;
    private final ZeroWatch zero = new ZeroWatch(IntakeIO.NAME);
    private double pivotTargetDegrees = IntakeConstants.PIVOT_START_ANGLE;
    private double rollerSpeed = 0.0;

    // Automatic jam clearing. The subsystem owns this entirely: whoever calls
    // setRollerSpeed just asks for intake, and if a piece wedges, the roller
    // reverses itself for a moment and goes back to intaking. Nothing upstream
    // has to notice.
    private boolean jammed = false;
    private boolean unjamming = false;
    private double stallStartTime = -1.0;  // -1 = not stalling right now
    private double unjamStartTime = -1.0;  // -1 = not reversing right now

    // ------------------------------------------------------------------
    // LIVE TUNABLES. See TUNING-PROTOCOL.md for the contract and Arm.java for
    // the pattern.
    //
    // The jam-clearing numbers below are the strongest case for live tuning
    // anywhere in this template. The only honest way to set them is to jam the
    // intake on purpose and watch Intake/Jammed, and doing that through a
    // redeploy loop is a dozen deploys and most of an afternoon.
    //
    // NOT here: PIVOT_GEAR_RATIO, PIVOT_START_ANGLE, PIVOT_COSINE_OFFSET_DEG,
    // the CAN IDs and the inversions. PIVOT_START_ANGLE is the pivot's mechanism
    // ZERO, so it decides what "deployed" and "retracted" mean; see the comments
    // beside them in IntakeConstants.
    //
    // ALSO NOT here, and this one is a gap rather than a decision:
    // ROLLER_INTAKE_SPEED and ROLLER_EJECT_SPEED. The Superstructure reads those
    // two constants itself and passes the number to setRollerSpeed, so a live
    // knob here would be a control that moved nothing - which is worse than no
    // control at all. Publishing them means the Superstructure calling a named
    // method instead.
    // ------------------------------------------------------------------
    private static final String GROUP = "Picking up game pieces";

    private final LoggedTunableNumber pivotKP = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotKP", IntakeConstants.PIVOT_kP)
            .label("Intake: how hard the arm holds its angle (P)")
            .group(GROUP)
            .unit("volts per rotation of error")
            .range(0.0, 200.0)
            .step(1.0)
            .constant("IntakeConstants.PIVOT_kP")
            .describe("How hard the intake arm pushes when it is not at the angle it was told "
                    + "to hold. Raise it if the intake does not drop all the way down; lower "
                    + "it if it slams into its stops.")
            .build());
    private final LoggedTunableNumber pivotKI = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotKI", IntakeConstants.PIVOT_kI)
            .label("Intake: fixes a small permanent error (I)")
            .group(GROUP)
            .unit("volts per rotation of accumulated error")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("IntakeConstants.PIVOT_kI")
            .describe("Builds up extra push when the intake arm settles a little short every "
                    + "time. Usually leave it at zero.")
            .build());
    private final LoggedTunableNumber pivotKD = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotKD", IntakeConstants.PIVOT_kD)
            .label("Intake: damping (D)")
            .group(GROUP)
            .unit("volts per rotation/sec of error change")
            .range(0.0, 20.0)
            .step(0.05)
            .constant("IntakeConstants.PIVOT_kD")
            .describe("Slows the intake arm as it arrives. Raise it if the intake bounces when "
                    + "it deploys.")
            .build());
    private final LoggedTunableNumber pivotKG = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotKG", IntakeConstants.PIVOT_kG)
            .label("Intake: voltage to hold its own weight")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 12.0)
            .step(0.05)
            .constant("IntakeConstants.PIVOT_kG")
            .describe("Push that cancels gravity on the intake arm, strongest when the arm is "
                    + "horizontal. It only means anything if the angles are measured from "
                    + "horizontal - see IntakeConstants.PIVOT_COSINE_OFFSET_DEG. The upper "
                    + "bound is the battery: nothing above 12 volts is a gain.")
            .build());

    private final LoggedTunableNumber pivotMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotMaxVelocity", Resolved.IntakePivot.maxVelocity())
            .label("Intake: top deploy speed")
            .group(GROUP)
            .unit("degrees per second")
            .range(LiveRanges.min("Intake/PivotMaxVelocity"), LiveRanges.max("Intake/PivotMaxVelocity"))
            .step(10.0)
            .constant("IntakeConstants.PIVOT_MAX_VELOCITY")
            .describe("How fast the intake is allowed to swing down and back up. A quick "
                    + "intake wins cycles, so this is usually the fastest position mechanism "
                    + "on the robot.")
            .build());
    private final LoggedTunableNumber pivotMaxAcceleration = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotMaxAcceleration", Resolved.IntakePivot.maxAcceleration())
            .label("Intake: how briskly it gets up to speed")
            .group(GROUP)
            .unit("degrees per second squared")
            .range(LiveRanges.min("Intake/PivotMaxAcceleration"), LiveRanges.max("Intake/PivotMaxAcceleration"))
            .step(20.0)
            .constant("IntakeConstants.PIVOT_MAX_ACCELERATION")
            .describe("How hard the intake is allowed to start and stop. Lower it first if the "
                    + "intake hammers its hard stop on the way down.")
            .build());
    private final LoggedTunableNumber pivotProfileTolerance = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotProfileTolerance", IntakeConstants.PIVOT_MAXMOTION_PROFILE_TOLERANCE)
            .label("Intake: NEO profile lag allowance")
            .group(GROUP)
            .unit("degrees")
            .range(2.0, 90.0)
            .step(1.0)
            .constant("IntakeConstants.PIVOT_MAXMOTION_PROFILE_TOLERANCE")
            .describe("NEO motors only, and it does nothing on a Kraken. How far behind plan "
                    + "the intake arm may fall before the plan is redrawn. Keep it LOOSE: too "
                    + "SMALL a value makes a NEO intake deploy in slow motion.")
            .build());

    private final LoggedTunableNumber pivotAllowedError = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotAllowedError", IntakeConstants.PIVOT_ALLOWED_ERROR)
            .label("Intake: how close counts as arrived")
            .group(GROUP)
            .unit("degrees")
            .range(0.5, 15.0)
            .step(0.5)
            .constant("IntakeConstants.PIVOT_ALLOWED_ERROR")
            .describe("How near its target angle the intake must be before the robot counts it "
                    + "as deployed or stowed. This one can be generous: an intake a couple of "
                    + "degrees off still picks pieces up.")
            .build());
    private final LoggedTunableNumber pivotAtTargetMaxVelocity = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotAtTargetMaxVelocity", IntakeConstants.PIVOT_AT_TARGET_MAX_VELOCITY)
            .label("Intake: how slow counts as stopped")
            .group(GROUP)
            .unit("degrees per second")
            .range(1.0, 180.0)
            .step(1.0)
            .constant("IntakeConstants.PIVOT_AT_TARGET_MAX_VELOCITY")
            .describe("The intake arm must also be moving slower than this to count as "
                    + "arrived. Lower it if the robot moves on while the intake is still "
                    + "swinging.")
            .build());

    // The two angles an intake is made of, bounded by the SHIPPED travel (see
    // Elevator for why the bound is the shipped travel and not the live soft
    // limits).
    private final LoggedTunableNumber retractedAngle = presetAngle(
        "Intake/RetractedAngle", IntakeConstants.PIVOT_RETRACTED, "stowed", "PIVOT_RETRACTED",
        "Where the intake sits folded up inside the frame while the robot drives.");
    private final LoggedTunableNumber deployedAngle = presetAngle(
        "Intake/DeployedAngle", IntakeConstants.PIVOT_DEPLOYED, "down", "PIVOT_DEPLOYED",
        "How far the intake drops to reach the floor. \"It does not go down far enough to pick "
            + "anything up\" is this number, and it is a between-match adjustment.");

    // ---- Automatic jam clearing ----
    private final LoggedTunableNumber stallCurrentAmps = new LoggedTunableNumber(
        TunableSpec.number("Intake/StallCurrent", Resolved.IntakeRoller.stallCurrent())
            .label("Intake: current that means jammed")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Intake/StallCurrent"), LiveRanges.max("Intake/StallCurrent"))
            .step(1.0)
            .constant("IntakeConstants.ROLLER_STALL_CURRENT_AMPS")
            .describe("How hard the roller has to be straining before the robot calls it a "
                    + "jam. Keep it BELOW " + Resolved.IntakeRoller.appliedCurrentLimitKey()
                    + " with room to spare, because a real jam pins at that limit. Lower it if jams are not being "
                    + "noticed; raise it if the intake reverses when nothing is stuck.")
            .build());
    private final LoggedTunableNumber stallVelocityRps = new LoggedTunableNumber(
        TunableSpec.number("Intake/StallVelocity", IntakeConstants.ROLLER_STALL_VELOCITY_RPS)
            .label("Intake: speed below which it counts as stopped")
            .group(GROUP)
            .unit("motor rotations per second")
            .range(0.0, 40.0)
            .step(0.5)
            .constant("IntakeConstants.ROLLER_STALL_VELOCITY_RPS")
            .describe("The roller has to be turning slower than this AND straining before it "
                    + "counts as jammed. Free speed is roughly 75, so single digits really do "
                    + "mean \"basically not turning\".")
            .build());
    private final LoggedTunableNumber stallDebounceSec = new LoggedTunableNumber(
        TunableSpec.number("Intake/StallDebounce", IntakeConstants.ROLLER_STALL_DEBOUNCE_SEC)
            .label("Intake: how long a jam must last")
            .group(GROUP)
            .unit("seconds")
            .range(0.02, 1.0)
            .step(0.01)
            .constant("IntakeConstants.ROLLER_STALL_DEBOUNCE_SEC")
            .describe("How long the roller must keep straining before the robot believes it. "
                    + "Its job is to ignore roller spin-up, which for a moment looks exactly "
                    + "like a jam. Raise it if the intake reverses the instant it starts.")
            .build());
    private final LoggedTunableNumber unjamSpeed = new LoggedTunableNumber(
        TunableSpec.number("Intake/UnjamSpeed", IntakeConstants.ROLLER_UNJAM_SPEED)
            .label("Intake: reverse burst speed")
            .group(GROUP)
            .unit("fraction of full power, negative")
            .range(-1.0, 0.0)
            .step(0.05)
            .constant("IntakeConstants.ROLLER_UNJAM_SPEED")
            .describe("How hard the roller spins backwards to shake a wedged piece loose. Full "
                    + "reverse is the usual answer, because the point is to break the wedge "
                    + "quickly and get back to intaking.")
            .build());
    private final LoggedTunableNumber unjamDurationSec = new LoggedTunableNumber(
        TunableSpec.number("Intake/UnjamDuration", IntakeConstants.UNJAM_DURATION_SEC)
            .label("Intake: how long the reverse burst runs")
            .group(GROUP)
            .unit("seconds")
            .range(0.05, 1.5)
            .step(0.05)
            .constant("IntakeConstants.UNJAM_DURATION_SEC")
            .describe("How long one backwards burst lasts before the intake tries again. "
                    + "Raise it if one burst never clears the jam; lower it if the intake "
                    + "spends too long spitting pieces back out.")
            .build());

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber pivotSupplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotSupplyCurrentLimit", Resolved.IntakePivot.supplyCurrentLimit())
            .label("Intake arm: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Intake/PivotSupplyCurrentLimit"), LiveRanges.max("Intake/PivotSupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IntakeConstants.PIVOT_SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Intake/PivotSupplyCurrentLimit",
                    "How much current the intake arm may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber pivotStatorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotStatorCurrentLimit", Resolved.IntakePivot.statorCurrentLimit())
            .label("Intake arm: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Intake/PivotStatorCurrentLimit"), LiveRanges.max("Intake/PivotStatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IntakeConstants.PIVOT_STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Intake/PivotStatorCurrentLimit",
                    "The limit that protects the arm motor when it drives into a hard stop, "
                    + "which this mechanism does at both ends of its travel every cycle. Takes "
                    + "effect the next time the robot is disabled."))
            .build());
    private final LoggedTunableNumber rollerSupplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Intake/RollerSupplyCurrentLimit", Resolved.IntakeRoller.supplyCurrentLimit())
            .label("Intake roller: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Intake/RollerSupplyCurrentLimit"), LiveRanges.max("Intake/RollerSupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IntakeConstants.ROLLER_SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Intake/RollerSupplyCurrentLimit",
                    "How much current the roller may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber rollerStatorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Intake/RollerStatorCurrentLimit", Resolved.IntakeRoller.statorCurrentLimit())
            .label("Intake roller: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Intake/RollerStatorCurrentLimit"), LiveRanges.max("Intake/RollerStatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IntakeConstants.ROLLER_STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Intake/RollerStatorCurrentLimit",
                    "The number a jammed roller pins at, so it protects the motor AND sets "
                    + "the ceiling the jam detector works under. If you change it, move the "
                    + "\"current that means jammed\" knob to match, keeping that one lower. "
                    + "Takes effect the next time the robot is disabled."))
            .build());
    private final LoggedTunableNumber pivotMinAngle = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotMinAngle", IntakeConstants.PIVOT_MIN_ANGLE)
            .label("Intake: highest the arm may fold up")
            .group(GROUP)
            .unit("degrees")
            .range(-45.0, 45.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IntakeConstants.PIVOT_MIN_ANGLE")
            .describe("The software stop at the stowed end of the intake's travel. Takes "
                    + "effect the next time the robot is disabled.")
            .build());
    private final LoggedTunableNumber pivotMaxAngle = new LoggedTunableNumber(
        TunableSpec.number("Intake/PivotMaxAngle", IntakeConstants.PIVOT_MAX_ANGLE)
            .label("Intake: lowest the arm may drop")
            .group(GROUP)
            .unit("degrees")
            .range(0.0, 180.0)
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IntakeConstants.PIVOT_MAX_ANGLE")
            .describe("The software stop at the floor end of the intake's travel. Check the "
                    + "intake physically clears the bumpers before you widen it. Takes effect "
                    + "the next time the robot is disabled.")
            .build());
    private final TravelLimits travel = new TravelLimits("Intake", pivotMinAngle, pivotMaxAngle);

    /** One pivot angle, bounded by the shipped travel. */
    private static LoggedTunableNumber presetAngle(
            String key, double shipped, String name, String constantName, String description) {
        return new LoggedTunableNumber(
            TunableSpec.number(key, shipped)
                .label("Intake: " + name + " angle")
                .group(GROUP)
                .unit("degrees")
                .range(IntakeConstants.PIVOT_MIN_ANGLE, IntakeConstants.PIVOT_MAX_ANGLE)
                .step(0.5)
                .unsafeWhileEnabled() // the state machine asks for it every loop, so an edit would move it
                .constant("IntakeConstants." + constantName)
                .describe(description)
                .build());
    }

    public Intake(IntakeIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Intake"; }

    @Override
    public void holdStill() {
        holdCurrentPivotAngle();
        setRollerSpeed(0);
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        inputs.readTimeSec = Timer.getFPGATimestamp();
        Logger.processInputs("Intake", inputs);
        zero.update(inputs.pivotConnected, inputs.pivotRestarted, inputs.noZeroAtBoot, inputs.pivotPositionDeg,
            inputs.pivotVelocityDegPerSec, travel.length(), inputs.readTimeSec);

        // Non-short-circuit OR so every tunable's change edge is consumed each loop.
        // A SPARK that lost power has forgotten the live values, so "restarted" sends them all again.
        if (pivotKP.hasChanged() | pivotKI.hasChanged() | pivotKD.hasChanged() | pivotKG.hasChanged()
                | inputs.pivotRestarted) {
            io.setPivotGains(pivotKP.get(), pivotKI.get(), pivotKD.get(), pivotKG.get());
        }
        if (pivotMaxVelocity.hasChanged() | pivotMaxAcceleration.hasChanged() | inputs.pivotRestarted) {
            io.setPivotMotionProfile(pivotMaxVelocity.get(), pivotMaxAcceleration.get());
        }
        if (pivotProfileTolerance.hasChanged() | inputs.pivotRestarted) {
            io.setPivotProfileTolerance(pivotProfileTolerance.get());
        }
        // Declared unsafeWhileEnabled, so these only ever report a change while
        // the robot is DISABLED; the edit is held until then. Re-applying a config
        // does not command motion.
        if (pivotSupplyCurrentLimit.hasChanged() | pivotStatorCurrentLimit.hasChanged()
                | rollerSupplyCurrentLimit.hasChanged() | rollerStatorCurrentLimit.hasChanged()
                | inputs.pivotRestarted | inputs.rollerRestarted) {
            io.setCurrentLimits(pivotSupplyCurrentLimit.get(), pivotStatorCurrentLimit.get(),
                rollerSupplyCurrentLimit.get(), rollerStatorCurrentLimit.get());
        }
        if (travel.hasChanged()) {
            io.setPivotSoftLimits(travel.min(), travel.max());
            // Pull the standing target back into the new travel, or the pivot
            // would keep asking for an angle the controller now refuses and never
            // report "at target" again.
            pivotTargetDegrees = clampToTravel(pivotTargetDegrees);
        } else if (inputs.pivotRestarted) {
            io.setPivotSoftLimits(travel.min(), travel.max());
        }

        if (pivotActive && !zero.isLost()) {
            io.setPivotAngle(pivotTargetDegrees);
        } else {
            io.setPivotNeutral();
        }

        updateJamDetection();
        io.setRoller(unjamming ? unjamSpeed.get() : rollerSpeed);
    }

    /**
     * Watches the roller for a wedged game piece and reverses it briefly when it
     * finds one. Without this a jam simply stalls the motor until a human
     * notices, which in a match is never.
     *
     * A stall needs high current AND low speed together - see the constants for
     * why each is meaningless on its own. It is checked only while the roller is
     * being asked to INTAKE, so ejecting (which also pushes against things) and a
     * stopped roller are never mistaken for jams.
     */
    private void updateJamDetection() {
        boolean intaking = rollerSpeed > 0.0;
        boolean stallingNow = intaking
            && inputs.rollerStatorCurrentAmps >= stallCurrentAmps.get()
            && Math.abs(inputs.rollerVelocityRps) <= stallVelocityRps.get();

        // Debounce by requiring the condition to hold CONTINUOUSLY - any single
        // clean sample restarts the clock. What this exists to reject is roller
        // spin-up, which for a few tens of milliseconds looks exactly like a
        // stall: big current accelerating the roller, at near-zero speed.
        // Timer.getTimestamp() (NOT getFPGATimestamp) follows AdvantageKit's
        // deterministic time source, so a jam replays exactly as it happened.
        double now = Timer.getTimestamp();
        if (!stallingNow) {
            stallStartTime = -1.0;
        } else if (stallStartTime < 0.0) {
            stallStartTime = now;
        }
        jammed = stallStartTime >= 0.0
            && now - stallStartTime >= stallDebounceSec.get();

        if (!intaking) {
            unjamming = false; // somebody asked for something else, so do that at once
        }
        if (unjamming) {
            if (now - unjamStartTime >= unjamDurationSec.get()) {
                unjamming = false;
                // Make the detector earn a fresh debounce window before it can
                // fire again. A motor pushing a wedged piece BACKWARDS looks just
                // as stalled, so without this reset the next loop would start
                // another burst with no intaking in between - a loop that never
                // picks anything up.
                stallStartTime = -1.0;
                jammed = false;
            }
        } else if (jammed) {
            unjamming = true;
            unjamStartTime = now;
        }
    }

    public void deploy() { setPivotAngle(deployedAngle.get()); }
    public void retract() { setPivotAngle(retractedAngle.get()); }

    /** Holds exactly here, also when it was pushed past a soft limit by hand: holding must not move it. */
    public void holdCurrentPivotAngle() {
        pivotTargetDegrees = getPivotAngleDegrees();
        pivotActive = true;
    }

    /** True within a tenth of its travel from the stowed position. */
    @Override
    public boolean isNearStowed() {
        return Math.abs(getPivotAngleDegrees() - retractedAngle.get()) <= 0.1 * travel.length();
    }

    public void setPivotAngle(double degrees) {
        pivotTargetDegrees = clampToTravel(degrees);
        pivotActive = true;
    }

    /** The travel bounds, which are themselves live (and frozen while enabled). */
    private double clampToTravel(double degrees) {
        return travel.clamp(degrees);
    }

    public void setRollerSpeed(double dutyCycle) { rollerSpeed = dutyCycle; }

    @Override
    public void stop() {
        pivotActive = false;
        rollerSpeed = 0.0;
        // Drop any in-progress reverse burst: a jam detected a moment ago belongs
        // to a situation that is over, and carrying it forward would open the
        // next intake by running backwards for the rest of an old timer.
        unjamming = false;
        unjamStartTime = -1.0;
        stallStartTime = -1.0;
        jammed = false;
    }

    public double getPivotAngleDegrees() { return inputs.pivotPositionDeg; }
    public double getRollerCurrent() { return inputs.rollerSupplyCurrentAmps; }
    @Override
    public boolean isConnected() { return inputs.pivotConnected && inputs.rollerConnected; }
    /** True after its motor controller restarted and forgot the position. */
    @Override
    public boolean isZeroLost() { return zero.isLost(); }

    @AutoLogOutput(key = "Intake/PivotTargetDeg")
    public double getPivotTargetDegrees() { return pivotTargetDegrees; }

    /** At target means close AND slow (see Arm). */
    public boolean isPivotAtTarget() {
        return Math.abs(inputs.pivotPositionDeg - pivotTargetDegrees) <= pivotAllowedError.get()
            && Math.abs(inputs.pivotVelocityDegPerSec) <= pivotAtTargetMaxVelocity.get();
    }

    /** True while a game piece is confirmed wedged in the roller. Logged so the
     *  pit can find out afterwards whether a bad cycle was a jam. */
    @AutoLogOutput(key = "Intake/Jammed")
    public boolean isJammed() { return jammed; }

    /** True while the roller is running backwards to shake a jam loose. */
    @AutoLogOutput(key = "Intake/Unjamming")
    public boolean isUnjamming() { return unjamming; }

    @AutoLogOutput(key = "Intake/Deployed")
    public boolean isDeployed() {
        return Math.abs(inputs.pivotPositionDeg - deployedAngle.get()) <= pivotAllowedError.get();
    }
}
