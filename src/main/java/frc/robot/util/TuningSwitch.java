package frc.robot.util;

import java.nio.file.Files;
import java.nio.file.Path;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;

import frc.robot.Constants.LoggingConstants;

/**
 * The single answer to "is live tuning on right now?", and the only place that
 * answer is allowed to change.
 *
 * <h2>Why this exists</h2>
 * {@link LoggingConstants#TUNING_MODE} is a compile-time boolean. Turning tuning
 * on therefore means editing Java, rebuilding and redeploying, which is the exact
 * loop live tuning exists to remove: a team at an event with fifteen minutes
 * between matches does not have a redeploy to spare, so in practice they either
 * ship a season with tuning permanently on (the unsafe state) or never tune at
 * all. Worse, it makes the safe default and the useful state mutually exclusive,
 * so the shipped default is a value teams are pushed to change and then forget
 * about. A runtime switch splits those apart: the deployed code is always the
 * safe one, and turning tuning on is a deliberate act somebody performs, sees on
 * the driver station, and can undo in a second.
 *
 * <h2>The rules, in the order they are applied</h2>
 * <ol>
 *   <li><b>{@link LoggingConstants#TUNING_AVAILABLE} is a hard override.</b> When
 *       it is false this class never creates its control topic, never reads a
 *       persisted flag, and {@link #isEnabled()} returns false forever. That is
 *       how a team locks tuning out of a competition build entirely: one constant,
 *       and there is then nothing on the network for anybody to write to.
 *   <li><b>An attached FMS forces the switch off, immediately and
 *       unconditionally,</b> and it cannot be turned back on until the FMS is
 *       gone. See {@link #refresh()}; it is the most important code in this file.
 *   <li>Otherwise the switch is whatever the runtime request says, which starts
 *       at {@link LoggingConstants#TUNING_MODE} or at the remembered value from
 *       the last code restart.
 * </ol>
 *
 * <p>This class is a GATE, not a path around one. {@link LoggedTunableNumber} and
 * {@link LoggedTunableBoolean} still make their own
 * {@code DriverStation.isFMSAttached()} check on the path every mechanism reads
 * through, exactly as they did before. Two independent checks of the same fact is
 * the correct amount for a rule with no acceptable failure: this file could be
 * rewritten by somebody who has not read it, and the tunables would still refuse.
 *
 * <h2>How a person flips it</h2>
 * Write {@code true} to the boolean topic {@link #CONTROL_KEY}
 * ({@value #CONTROL_KEY}). In Elastic that is a Toggle Switch widget bound to
 * that topic; in Glass or AdvantageScope it is the same topic, editable in place.
 * The topic is published by the robot with the correct starting value, so the
 * widget shows the truth before anybody touches it. Nothing else on the robot
 * reads it, and writing to it cannot move a mechanism: it only decides whether a
 * later dashboard edit is allowed to reach one.
 *
 * <p>It is deliberately NOT a tunable. A tunable is gated by this switch, so a
 * switch that was itself a tunable would have to be exempt from its own gate, and
 * an exemption is precisely the "path around the lockout" this design refuses.
 *
 * <p>Static state, like {@link TuningManifest}, and for the same reason: tunables
 * are field initializers inside subsystems, so there is nothing to hand them an
 * instance of this. Everything here runs on the main robot thread (the tunables'
 * {@code get()} and {@code hasChanged()}, and {@code TuningManifest.periodic()});
 * nothing on the odometry thread touches it.
 */
public final class TuningSwitch {

    /**
     * The boolean topic a person writes to turn live tuning on and off.
     *
     * <p>Under the protocol's reserved {@code _} prefix because it is protocol
     * machinery rather than a tunable: it will never appear in the manifest, and
     * no mechanism reads it. It is the one reserved topic the robot READS; every
     * other one is published only.
     */
    public static final String CONTROL_KEY =
        TuningManifest.ROOT + "/" + TuningManifest.RESERVED_PREFIX + "Control/Enable";

    /**
     * Where the switch position is remembered between code restarts.
     *
     * <h3>The choice, and why</h3>
     * <b>It survives a code restart. It does not survive a power cycle.</b>
     *
     * <p>A redeploy is the most common event in a tuning session: change a line,
     * redeploy, keep tuning. If the switch reset on every redeploy, a team would
     * re-enable it ten times in an afternoon, get tired of that, and set the
     * compile-time constant true for the rest of the season, which is the state
     * this whole feature exists to make unnecessary. So a code restart keeps it.
     *
     * <p>A power cycle is different in kind. It is the boundary between the pit
     * and the field, between one day and the next, and between the person who
     * turned tuning on and whoever rolls the robot out next. A robot that has been
     * switched off and on again must come up running exactly the code that was
     * deployed to it, with no memory of what somebody was doing an hour ago. That
     * is also the honest reading of "the default state is off": off is what a
     * fresh start means.
     *
     * <p>{@link LoggingConstants#TUNING_SURVIVES_POWER_CYCLE} opts out, for the
     * team on a bench doing one mechanism all day, who power-cycles constantly and
     * would otherwise re-enable constantly. It is a real convenience with a real
     * cost, so it is a constant somebody has to go and change, and the log says
     * which way it is set.
     *
     * <h3>How the distinction is made</h3>
     * Two independent mechanisms, either of which alone gives the right answer:
     * <ul>
     *   <li>The flag lives in {@code /tmp}, which on the roboRIO's Linux is a
     *       RAM-backed filesystem. Restarting the robot program does not touch it;
     *       rebooting the controller erases all of it.
     *   <li>The flag records the controller's uptime at the moment it was written.
     *       A stamp from further into the machine's life than the machine has
     *       currently lived can only mean it rebooted in between, so the flag is
     *       discarded. If the uptime cannot be read at all, nothing is remembered,
     *       because "default off" is the safe branch of every question here.
     * </ul>
     * On a laptop ({@code simulateJava}, unit tests, replay) nothing is written at
     * all. A developer machine's temp directory is shared by every project and
     * every run, a simulated robot is never in a match, and a test suite that can
     * be influenced by a file left behind by an earlier test is not a test suite.
     */
    private static final String FLAG_FILE_NAME = "frc-tuning-switch-on";

    private TuningSwitch() {}

    /** The request channel. Null until the first refresh, and forever when tuning is unavailable. */
    private static LoggedNetworkBoolean request;
    /** What the robot is actually doing. The only value {@link #isEnabled()} returns. */
    private static boolean enabled;
    /** False until the first evaluation, so the boot state is logged like any other change. */
    private static boolean stateKnown;
    /** One complaint per session about a flag file that could not be written. */
    private static boolean warnedAboutPersistence;
    /** One driver station line per FMS attachment, not one per loop. */
    private static boolean fmsLockoutAnnounced;

    // ------------------------------------------------------------------
    // The gate
    // ------------------------------------------------------------------

    /**
     * True when a dashboard edit is currently allowed to reach a mechanism.
     *
     * <p>This is the replacement for reading {@code LoggingConstants.TUNING_MODE}
     * directly. It is false while an FMS is attached, false when the compile-time
     * hard override says tuning is unavailable, and false by default.
     */
    public static boolean isEnabled() {
        refresh();
        return enabled;
    }

    /**
     * The switch POSITION, ignoring the FMS: what tuning would be if the robot
     * were not on a field. Published as {@code /Tuning/_Status/TuningMode} so a
     * client can keep computing {@code Writable = TuningMode AND NOT FmsAttached}
     * the way the protocol document describes, and so a panel can say "the switch
     * is on, the field is why you cannot type" instead of just going gray.
     *
     * <p>In practice this equals {@link #isEnabled()} except in the loop where an
     * FMS attaches, because attaching one also turns the switch itself off.
     */
    public static boolean isRequested() {
        refresh();
        return LoggingConstants.TUNING_AVAILABLE && request != null && request.get();
    }

    /** The compile-time hard override: false means tuning does not exist in this build. */
    public static boolean isAvailable() {
        return LoggingConstants.TUNING_AVAILABLE;
    }

    /** The topic to write to, or an empty string when this build has tuning locked out. */
    public static String controlTopic() {
        return LoggingConstants.TUNING_AVAILABLE ? CONTROL_KEY : "";
    }

    /**
     * Evaluates the switch once at startup so the boot state reaches the console
     * and the log before any subsystem is built. Optional: every call to
     * {@link #isEnabled()} does the same work, and the tunables call it every loop.
     */
    public static void initialize() {
        refresh();
    }

    // ------------------------------------------------------------------

    /**
     * Re-evaluates the switch. Called from {@link #isEnabled()}, which every
     * tunable calls every loop, so this runs continuously without anything having
     * to remember to schedule it. Cheap: a cached DriverStation flag and a field
     * read, with file I/O only on an actual change of state.
     */
    private static void refresh() {
        if (!LoggingConstants.TUNING_AVAILABLE) {
            // The hard override, and it is deliberately the first thing here: no
            // control topic is ever created, so there is nothing on the network to
            // write to, nothing to persist, and nothing to get wrong.
            return;
        }
        if (request == null) {
            open();
        }

        boolean fms = DriverStation.isFMSAttached();

        if (fms) {
            // ================= THE MOST IMPORTANT LINES HERE =================
            // On an FMS the switch is off. Not "off unless overridden", not "off
            // until the operator confirms", not "held and applied at the next
            // disable": off, this loop, with no way to ask for anything else until
            // the field lets go of the robot.
            //
            // The request topic is forced false as well, for two reasons. It makes
            // the dashboard show the truth rather than a toggle that reads ON while
            // the robot ignores it, and it means a "true" left standing in the
            // topic cannot spring back to life the instant the match ends and the
            // FMS detaches. An edit made during a lockout is erased, never queued;
            // that rule is what makes the lockout something a team can reason about.
            if (!fmsLockoutAnnounced) {
                fmsLockoutAnnounced = true;
                // Covers the case update() below cannot: a robot whose code STARTS
                // on a field with the switch already asking to be on, either
                // because TUNING_MODE was left true in the deployed build or
                // because the robot rebooted mid-event. There is no transition to
                // report there, and silence would be the robot quietly disagreeing
                // with its own dashboard. When there IS a transition, update()
                // logs it and this stays quiet rather than saying it twice.
                if (!enabled && (request.get() || LoggingConstants.TUNING_MODE)) {
                    DriverStation.reportWarning(
                        "[Tuning] An FMS is attached, so live tuning is OFF and the switch cannot "
                        + "be turned on, even though this build asked for it. The robot is running "
                        + "the deployed code plus anything already applied before the match; see "
                        + "/Tuning/_Snapshot.", false);
                }
            }
            if (request.get() && !Logger.hasReplaySource()) {
                request.set(false);
            }
            update(false, "an FMS is attached");
            return;
        }
        fmsLockoutAnnounced = false;

        boolean requested = request.get();
        update(requested, requested ? "the runtime switch is ON" : "the runtime switch is OFF");
    }

    /** Applies a new state, logging the transition. Does nothing when unchanged. */
    private static void update(boolean next, String reason) {
        if (stateKnown && next == enabled) {
            return;
        }
        boolean first = !stateKnown;
        stateKnown = true;
        enabled = next;

        // Into the log first, because this is the field that answers "the robot
        // was not doing what the deployed code says, and nobody wrote down why".
        Logger.recordOutput("Tuning/Enabled", enabled);
        Logger.recordOutput("Tuning/EnabledReason", reason);

        String line = "[Tuning] Live tuning is " + (enabled ? "ON" : "OFF") + ": " + reason
            + ". Values a dashboard sends " + (enabled ? "WILL" : "will NOT")
            + " reach a mechanism.";
        System.out.println(line);
        if (enabled || !first) {
            // A driver station warning for anything a person needs to notice: the
            // robot coming up with tuning already on, and every change either way
            // after that. The one case left silent is the ordinary boot with tuning
            // off, which is the default and is not news.
            DriverStation.reportWarning(line, false);
        }

        remember(enabled);
    }

    /** Opens the control topic, seeded with what the deployed code and the last restart say. */
    private static void open() {
        boolean remembered = recall();
        // TUNING_MODE is now the switch's STARTING position rather than a
        // permanent state: a team that deploys with it true gets tuning from boot
        // exactly as before, and gains the ability to turn it off from the
        // dashboard without a redeploy, which is strictly the safer direction.
        boolean start = LoggingConstants.TUNING_MODE || remembered;
        request = new LoggedNetworkBoolean(CONTROL_KEY, start);
        if (remembered) {
            System.out.println("[Tuning] The tuning switch was ON before the last code restart, "
                + "so it is ON again. "
                + (LoggingConstants.TUNING_SURVIVES_POWER_CYCLE
                    ? "TUNING_SURVIVES_POWER_CYCLE is true, so it survives the next power cycle too."
                    : "It will be OFF again after the next power cycle."));
        }
    }

    // ------------------------------------------------------------------
    // Remembering the switch across a code restart. See FLAG_FILE_NAME.
    // ------------------------------------------------------------------

    /** The flag file, or null when this robot must not remember anything (any laptop). */
    private static Path flagFile() {
        if (!RobotBase.isReal()) {
            return null;
        }
        return LoggingConstants.TUNING_SURVIVES_POWER_CYCLE
            // Flash, alongside the deployed code: outlives a reboot on purpose.
            ? Path.of(Filesystem.getOperatingDirectory().getPath(), FLAG_FILE_NAME)
            // RAM: a reboot takes the whole filesystem with it.
            : Path.of("/tmp", FLAG_FILE_NAME);
    }

    /** True when the switch was on before this code started, and that still counts. */
    private static boolean recall() {
        Path file = flagFile();
        if (file == null || !Files.exists(file)) {
            return false;
        }
        try {
            if (LoggingConstants.TUNING_SURVIVES_POWER_CYCLE) {
                return true; // the team asked for the flag to outlive a reboot
            }
            double stamped = Double.parseDouble(Files.readString(file).trim());
            double now = uptimeSeconds();
            if (Double.isNaN(now) || stamped > now) {
                // Written further into a life than this machine has lived, so it
                // was a different life: the controller rebooted. Delete rather than
                // ignore, so one stale flag cannot outlive several power cycles.
                Files.deleteIfExists(file);
                return false;
            }
            return true;
        } catch (Exception ex) {
            // Unreadable, unparseable, or a permissions problem. Every one of those
            // means "cannot prove the switch should be on", and the safe answer to
            // that is off.
            return false;
        }
    }

    /** Writes or clears the flag. Failures are logged once and are never fatal. */
    private static void remember(boolean on) {
        Path file = flagFile();
        if (file == null) {
            return;
        }
        try {
            if (!on) {
                Files.deleteIfExists(file);
                return;
            }
            double uptime = uptimeSeconds();
            if (Double.isNaN(uptime) && !LoggingConstants.TUNING_SURVIVES_POWER_CYCLE) {
                // With no uptime there is no way to tell a redeploy from a power
                // cycle, and a flag that might outlive a power cycle is not the
                // thing that was promised. Remember nothing instead.
                warnOnce("[Tuning] Could not read the controller uptime, so the tuning switch "
                    + "will not be remembered across a code restart. Tuning still works; you "
                    + "will just turn it on again after each redeploy.");
                return;
            }
            Files.writeString(file, Double.isNaN(uptime) ? "0" : Double.toString(uptime));
        } catch (Exception ex) {
            warnOnce("[Tuning] Could not write " + file + " (" + ex.getMessage()
                + "), so the tuning switch will not be remembered across a code restart.");
        }
    }

    /** Seconds since the controller booted, or NaN where that cannot be read. */
    private static double uptimeSeconds() {
        try {
            // Linux, which is what the roboRIO and SystemCore both run. The first
            // field is seconds since boot. Deliberately not a WPILib timer: those
            // measure the robot PROGRAM's life, which is the exact thing a redeploy
            // resets and therefore cannot tell a redeploy from a power cycle.
            String[] fields = Files.readString(Path.of("/proc/uptime")).trim().split("\\s+");
            return Double.parseDouble(fields[0]);
        } catch (Exception ex) {
            return Double.NaN;
        }
    }

    private static void warnOnce(String message) {
        if (!warnedAboutPersistence) {
            warnedAboutPersistence = true;
            DriverStation.reportWarning(message, false);
        }
    }
}
