package frc.robot.util;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import edu.wpi.first.wpilibj.DriverStation;

/**
 * A boolean you can toggle LIVE from a dashboard (NetworkTables), logged/replayed
 * via AdvantageKit. The boolean companion to {@link LoggedTunableNumber} - handy
 * for enabling/disabling a behavior while testing (e.g. a brake-mode toggle or a
 * feature flag) without redeploying. Poll {@link #hasChanged()} from periodic to
 * react when it flips.
 *
 * <p>Same contract as {@link LoggedTunableNumber} (see TUNING-PROTOCOL.md at the
 * repository root), minus the clamp: a boolean's type is its own bound, so there
 * are only two values a client can ever send and both of them are in range. The
 * lockouts and the enabled-freeze are identical, and they are the parts that
 * matter here: "brake mode off" is exactly the sort of flag that must not flip
 * under a robot that is holding an arm up.
 */
public class LoggedTunableBoolean {

    private final TunableSpec spec;
    /** The REQUEST channel: what a client asked for. Not what the robot uses. */
    private final LoggedNetworkBoolean request;

    private boolean lastRequest;
    /** What the robot is actually using. Only this ever reaches a mechanism. */
    private boolean applied;
    private boolean changed;
    /** True while a lockout is discarding writes. See {@link #refresh()}. */
    private boolean lockedOut;

    /**
     * The original constructor, kept working so every existing call site compiles
     * unchanged. It produces an UNDECLARED spec: no label and an assumption that
     * the flag is safe to change while enabled. Prefer
     * {@link #LoggedTunableBoolean(TunableSpec)} for anything new, and you MUST
     * use it for a flag that is not safe to flip on a moving robot.
     */
    public LoggedTunableBoolean(String key, boolean defaultValue) {
        this(TunableSpec.legacyBoolean(key, defaultValue));
    }

    /** Declares a toggle together with the metadata a client needs to render it. */
    public LoggedTunableBoolean(TunableSpec spec) {
        if (spec.type() != TunableSpec.Type.BOOLEAN) {
            throw new IllegalArgumentException(
                "[Tuning] '" + spec.key() + "' is a NUMBER spec; use LoggedTunableNumber");
        }
        this.spec = spec;
        this.request = new LoggedNetworkBoolean(
            TuningManifest.ROOT + "/" + spec.key(), spec.defaultAsBoolean());
        this.lastRequest = spec.defaultAsBoolean();
        this.applied = spec.defaultAsBoolean();
        // Registered LAST, once every field above is set: the manifest holds a
        // reference to get() and may call it on the very next loop.
        TuningManifest.register(spec, this::get);
    }

    /** The metadata this toggle was declared with. */
    public TunableSpec spec() {
        return spec;
    }

    /**
     * The value the robot is actually using: the deployed constant until a change
     * has been ACCEPTED, and the accepted change after that. There is no clamp
     * because there is nothing out of range to clamp; the gates below are the
     * enforcement, and they are on the robot for the same reason the number's
     * clamp is (see {@link LoggedTunableNumber#get()}).
     */
    public boolean get() {
        refresh();
        return applied;
    }

    /**
     * True once each time the value changes (poll from periodic). Locked out when
     * tuning mode is off or the FMS is attached; edits made while locked are
     * discarded, not deferred. The exception is a toggle declared
     * {@link TunableSpec.Builder#unsafeWhileEnabled()}, whose changes are HELD
     * while the robot is enabled and applied at the next disable.
     */
    public boolean hasChanged() {
        refresh();
        boolean result = changed;
        changed = false;
        return result;
    }

    /** See {@link LoggedTunableNumber}'s refresh(); the gates are identical. */
    private void refresh() {
        boolean requested = request.get();

        // The runtime switch, plus the FMS check kept alongside it for the same
        // reason as in LoggedTunableNumber: this is the path a value actually
        // travels to a mechanism, and "never on a field" must not depend on one
        // class being correct. "Brake mode off" is exactly the sort of flag that
        // must not flip under a robot holding an arm up in a match.
        if (!TuningSwitch.isEnabled() || DriverStation.isFMSAttached()) {
            lockedOut = true;
            lastRequest = requested;
            return;
        }

        if (lockedOut) {
            // The lockout just lifted. Re-seed the request topic with what the
            // robot is actually using and re-baseline against that, for the reason
            // spelled out in LoggedTunableNumber.refresh(): a discarded edit is
            // absorbed into lastRequest, so without this the standing request can
            // never be seen as a change again.
            //
            // A boolean makes the failure worse than a number does, which is why
            // this is not just symmetry. There are only two values, so "type a
            // different number and type it back" is "flip it and flip it back",
            // and until somebody does, a toggle a client flipped during the
            // lockout reads ON while the robot runs OFF. That is a dashboard
            // saying brake mode is on over a robot that is coasting.
            lockedOut = false;
            lastRequest = applied;
            if (!Logger.hasReplaySource()) {
                request.set(applied);
            }
            return;
        }

        if (!spec.safeWhileEnabled() && DriverStation.isEnabled()) {
            // Held, not discarded: lastRequest stays put so the next refresh after
            // the disable sees the flip as new and applies it then.
            return;
        }

        if (requested != lastRequest) {
            lastRequest = requested;
            applied = requested;
            changed = true;
        }
    }
}
