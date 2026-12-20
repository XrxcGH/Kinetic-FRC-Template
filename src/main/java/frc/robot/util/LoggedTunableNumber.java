package frc.robot.util;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * A constant you can tune LIVE from a dashboard (NetworkTables) instead of
 * redeploying, backed by AdvantageKit's {@link LoggedNetworkNumber} so the value
 * is logged (and replayed). Use it while dialing in a gain, then paste the final
 * value into {@link frc.robot.Constants} and remove the tunable.
 *
 * <p>The full contract, including everything a non-Java client needs, is
 * <b>TUNING-PROTOCOL.md</b> at the repository root. The short version:
 *
 * <ul>
 *   <li>A client WRITES to {@code /Tuning/<key>}. That is a request, not a command.
 *   <li>The robot publishes what it is actually using to
 *       {@code /Tuning/_Applied/<key>}, which is the only value that means anything.
 *   <li>Every read is clamped to the spec's range. See {@link #get()}.
 *   <li>Nothing is applied while the FMS is attached, or while the runtime
 *       {@link TuningSwitch} is off (which is how the template ships, and which
 *       an attached FMS forces).
 *   <li>A value marked {@link TunableSpec.Builder#unsafeWhileEnabled()} is frozen
 *       while the robot is enabled and picks up the pending edit at the next disable.
 * </ul>
 *
 * <p>State-based friendly: {@link #hasChanged()} is a poll (no Command/Trigger), so
 * a subsystem/superstructure can re-apply config when the value changes:
 * <pre>
 *   private final LoggedTunableNumber kP = new LoggedTunableNumber(
 *       TunableSpec.number("Arm/kP", ArmConstants.kP)
 *           .label("Arm P gain")
 *           .unit("volts per rotation of error")
 *           .range(0.0, 200.0)
 *           .step(1.0)
 *           .constant("ArmConstants.kP")
 *           .describe("How hard the arm pushes to reach its target angle.")
 *           .build());
 *   ... if (kP.hasChanged()) io.setGains(kP.get()); // in periodic()
 * </pre>
 *
 * <p>There is deliberately NO change callback. The only way to notice an edit is
 * to poll from a subsystem's {@code periodic()}, which is already the mechanism's
 * normal control path, so a value being typed on a dashboard cannot by itself
 * make anything move. A listener API would make that guarantee impossible to
 * keep, which is why one is not offered.
 */
public class LoggedTunableNumber {

    private final TunableSpec spec;
    /** The REQUEST channel: what a client asked for. Not what the robot uses. */
    private final LoggedNetworkNumber request;

    /** Last request the lockouts have looked at, for edge detection. */
    private double lastRequest;
    /** What the robot is actually using. Only this ever reaches a mechanism. */
    private double applied;
    /** Set when a change is accepted; consumed by {@link #hasChanged()}. */
    private boolean changed;
    /**
     * True while a lockout is discarding writes, so the loop the lockout LIFTS on
     * can be told apart from every loop after it. See {@link #refresh()}; without
     * this the request channel goes permanently deaf to the value standing in it.
     */
    private boolean lockedOut;

    /**
     * The original constructor, kept working so every existing call site compiles
     * unchanged. It produces an UNDECLARED spec: no label, no unit, no meaningful
     * range, and an assumption that the value is safe to change while enabled.
     * See {@link TunableSpec#legacy(String, double)} for exactly what that costs.
     * Prefer {@link #LoggedTunableNumber(TunableSpec)} for anything new.
     */
    public LoggedTunableNumber(String key, double defaultValue) {
        this(TunableSpec.legacy(key, defaultValue));
    }

    /** Declares a tunable together with the metadata a client needs to render it. */
    public LoggedTunableNumber(TunableSpec spec) {
        if (spec.type() != TunableSpec.Type.NUMBER) {
            throw new IllegalArgumentException(
                "[Tuning] '" + spec.key() + "' is a BOOLEAN spec; use LoggedTunableBoolean");
        }
        this.spec = spec;
        // Published under /Tuning so tunables are grouped in the dashboard.
        this.request = new LoggedNetworkNumber(
            TuningManifest.ROOT + "/" + spec.key(), spec.defaultValue());
        this.lastRequest = spec.defaultValue();
        this.applied = spec.defaultValue();
        // Registered LAST, once every field above is set: the manifest holds a
        // reference to get() and may call it on the very next loop.
        TuningManifest.register(spec, this::get);
    }

    /** The metadata this tunable was declared with. */
    public TunableSpec spec() {
        return spec;
    }

    /**
     * The value the robot is actually using: the deployed constant until an edit
     * has been ACCEPTED, and the accepted edit after that.
     *
     * <p>In replay this follows the recorded value, because the underlying
     * {@link LoggedNetworkNumber} is an AdvantageKit dashboard input and reads
     * from the log rather than from NetworkTables.
     */
    public double get() {
        refresh();
        // THE CLAMP, and it lives HERE rather than in whatever client drew the
        // control, because a NetworkTables topic is writable by anything that can
        // reach the robot's network: a client with a bug, a client built against
        // an older manifest that has since narrowed this range, a slider dragged
        // to its end by somebody who does not know what it does, a laptop that
        // reconnects and republishes a stale cached value, or a units mix-up that
        // turns 0.5 into 500. Bounds drawn in a user interface are a courtesy to
        // the person using it. They are not enforcement, because nothing compels a
        // client to honor them and the robot cannot tell a well-behaved client
        // from a broken one. Every read of this tunable goes through this method,
        // so this is the one place in the system where a bound is a fact rather
        // than a suggestion. refresh() already sanitized the value; clamping again
        // costs two comparisons and means this line stays true even if refresh()
        // is someday rewritten by somebody who has not read this comment.
        return MathUtil.clamp(applied, spec.minimum(), spec.maximum());
    }

    /**
     * True once each time the value changes (poll from periodic). Locked out when
     * tuning mode is off or the FMS is attached - a stray dashboard edit must
     * never change a gain mid-match. Edits made WHILE locked are DISCARDED, not
     * silently applied on unlock.
     *
     * <p>A tunable declared {@link TunableSpec.Builder#unsafeWhileEnabled()} is the
     * one exception to "discarded": while the robot is ENABLED its edits are held,
     * not thrown away, and take effect at the next disable.
     */
    public boolean hasChanged() {
        refresh();
        boolean result = changed;
        changed = false;
        return result;
    }

    /**
     * Moves the request into {@code applied} if, and only if, every gate allows it.
     * Idempotent within a loop: the underlying {@link LoggedNetworkNumber} samples
     * NetworkTables once per cycle, so calling this from both {@link #get()} and
     * {@link #hasChanged()} in the same loop sees the same request twice.
     */
    private void refresh() {
        double requested = request.get();

        // A non-finite request is a client bug, never an intention. Clamping NaN
        // returns NaN (every comparison against NaN is false), and a NaN gain
        // propagates silently into a motor controller as a request nobody can read
        // back off the log, so it is turned into the deployed default here instead.
        if (!Double.isFinite(requested)) {
            requested = spec.defaultValue();
        }
        // Compare the SANITIZED value, not the raw one, so a client hammering
        // out-of-range numbers does not report a "change" every loop and make the
        // subsystem re-apply identical gains over CAN fifty times a second.
        requested = MathUtil.clamp(requested, spec.minimum(), spec.maximum());

        // TuningSwitch.isEnabled() is the runtime switch (default OFF, forced off
        // by an FMS, absent entirely when LoggingConstants.TUNING_AVAILABLE is
        // false). The isFMSAttached() check is kept alongside it ON PURPOSE and is
        // not redundant defensive noise: it is the one rule with no acceptable
        // failure, this is the path every mechanism's value actually travels, and
        // a check here holds even if the switch above is someday rewritten by
        // somebody who has not read it.
        if (!TuningSwitch.isEnabled() || DriverStation.isFMSAttached()) {
            // Locked out. Track the request so the edit is DISCARDED: the value a
            // team typed in the pit must not spring to life the moment the robot
            // leaves the field.
            lockedOut = true;
            lastRequest = requested;
            return;
        }

        if (lockedOut) {
            // The lockout just lifted, and this branch is the whole reason the
            // lockedOut flag exists.
            //
            // Discarding a locked-out edit means absorbing it into lastRequest,
            // and lastRequest is also what change detection compares against. So
            // without this branch the two rules collide: the number a client wrote
            // while locked is now BOTH discarded and already-seen, the comparison
            // below can never fire for it again, and the robot is deaf to the
            // value standing in its own request topic. Concretely, and this is the
            // very first thing a team does: the template ships with live tuning
            // off, somebody types a new gain, nothing happens, they flip the
            // runtime switch on, and nothing happens THEN either, because the
            // robot already counted that number as seen. The only escape is to
            // type some other number and type it back, which nobody guesses.
            //
            // So on the loop the lockout lifts, the robot re-seeds the request
            // topic with what it is actually using and re-baselines against that.
            // The pending edit is still discarded, exactly as promised. What
            // changes is that the topic now tells the truth instead of showing a
            // number the robot has silently refused, so /Tuning/<key> and
            // /Tuning/_Applied/<key> agree again (TUNING-PROTOCOL.md makes a
            // client read that agreement as "the robot is using this"), and the
            // next thing a person types is genuinely new and is honored.
            //
            // Not written during replay: there the request comes from the log, so
            // a write would only litter NetworkTables, and the recorded run
            // already wrote it. Everything else here runs identically either way,
            // which is what keeps a replay faithful.
            lockedOut = false;
            lastRequest = applied;
            if (!Logger.hasReplaySource()) {
                request.set(applied);
            }
            return;
        }

        if (!spec.safeWhileEnabled() && DriverStation.isEnabled()) {
            // Frozen, not discarded. lastRequest is deliberately NOT updated, so
            // the next refresh after the robot is disabled sees the edit as new
            // and applies it then. This is the current-limit / soft-limit /
            // gear-ratio / mechanism-zero case: changing one of those on a moving
            // mechanism is how a gearbox gets stripped.
            return;
        }

        if (requested != lastRequest) {
            lastRequest = requested;
            applied = requested;
            changed = true;
        }
    }
}
