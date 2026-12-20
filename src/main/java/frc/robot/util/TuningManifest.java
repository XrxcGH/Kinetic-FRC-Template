package frc.robot.util;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;

import frc.robot.Constants.LoggingConstants;

/**
 * The robot side of the tuning protocol: it collects every {@link TunableSpec}
 * declared anywhere in the code and publishes ONE machine-readable description of
 * the whole tunable surface, so a client can build a safe control panel without
 * anybody hand-maintaining a second copy of the list.
 *
 * <p><b>The specification is <a href="../../../../../../../TUNING-PROTOCOL.md">
 * TUNING-PROTOCOL.md</a> at the repository root.</b> That file, not this class,
 * is what a client team implements against; this class is one implementation of
 * it. If the two ever disagree, the document is the contract and this is the bug.
 *
 * <h2>What lands on NetworkTables</h2>
 * <pre>
 *   /Tuning/&lt;key&gt;                 the REQUEST. Read/write. A client writes here.
 *   /Tuning/_Applied/&lt;key&gt;        the ANSWER. Robot-published, read-only in practice.
 *   /Tuning/_Manifest             JSON: every entry, with bounds and descriptions.
 *   /Tuning/_ManifestRevision     bumps whenever _Manifest changes.
 *   /Tuning/_Snapshot             paste-ready list of values that differ from the code.
 *   /Tuning/_Status/Writable      false = the robot is ignoring every edit right now.
 *   /Tuning/_Status/TuningMode    the live tuning switch (see TuningSwitch).
 *   /Tuning/_Status/FmsAttached   true on an FMS. Forces Writable false.
 *   /Tuning/_Status/Enabled       true when the robot is enabled (freezes unsafe entries).
 *   /Tuning/_Status/Protocol      protocol version string.
 *   /Tuning/_Status/SessionId     new every time the robot code starts.
 *   /Tuning/_Status/Overrides     how many values currently differ from the deployed code.
 *   /Tuning/_Status/TuningAvailable  LoggingConstants.TUNING_AVAILABLE: false = no switch exists.
 *   /Tuning/_Status/CompiledTuningMode  LoggingConstants.TUNING_MODE, the switch's boot position.
 *   /Tuning/_Status/ControlTopic  the topic a person WRITES to turn tuning on ("" if unavailable).
 *   /Tuning/_Control/Enable       THE RUNTIME SWITCH. The one reserved topic the robot reads.
 * </pre>
 *
 * <p>{@code _Status/TuningMode} is the switch position rather than the constant
 * compiled into the deployed code, so a client's
 * {@code Writable = TuningMode AND NOT FmsAttached} still holds and a panel
 * written against version 1.0 keeps working now that the switch moves at runtime.
 * The constant is published beside it as {@code _Status/CompiledTuningMode}.
 *
 * <p>Two separate topics per value is the whole trick, and it is why a client can
 * tell what it asked for apart from what it got. {@code /Tuning/&lt;key&gt;} is a
 * wish; {@code /Tuning/_Applied/&lt;key&gt;} is what the robot is actually using
 * after the lockouts, the enabled-freeze, and the clamp have had their say. A
 * single shared topic cannot express "you asked for 900, I am using 2" without
 * fighting the client for the value, which is how dashboards end up with sliders
 * that snap back while you drag them.
 *
 * <h2>Why this is a static registry</h2>
 * Tunables are declared as field initializers inside subsystems, which means they
 * are created before anything could hand them a manifest object to register with.
 * A static registry keeps declaring a tunable a ONE-line change at the point of
 * use, which is the only version of this that a team actually keeps up to date.
 * Everything here runs on the main robot thread (construction, then
 * {@link #periodic()} from RobotContainer); nothing on the odometry thread
 * touches it.
 */
public final class TuningManifest {

    /** The NT table every tunable lives under. */
    public static final String ROOT = "/Tuning";

    /** Keys starting with this belong to the protocol; no tunable may use it. */
    public static final String RESERVED_PREFIX = "_";

    /**
     * Bump the MINOR number for an additive change (a new field in an entry, a new
     * status key), and the MAJOR number when an existing key changes meaning. A
     * client should refuse to drive a robot whose major version it does not know.
     *
     * <p>1.1 added the runtime tuning switch: the {@code _Control/Enable} topic,
     * the {@code _Status/TuningAvailable}, {@code _Status/CompiledTuningMode},
     * {@code _Status/ControlTopic} and {@code _Status/Overrides} topics, and the
     * {@code tuningAvailable} / {@code switchable} / {@code controlTopic} fields
     * on the manifest document. Every one of those is additive, and a 1.0 client
     * ignores what it does not recognize, which is why the major number did not
     * move.
     */
    public static final String PROTOCOL_VERSION = "frc-tuning/1.1";

    /**
     * A fresh value every time the robot code starts, so a client can tell a
     * RECONNECT (its cached edits are still the ones the robot is running) from a
     * REBOOT or a redeploy (they are not, and every value is back to the deployed
     * default). Without it the two look identical from the outside: NT4 hands a
     * reconnecting client the current value of every topic either way, and
     * {@link #revision} restarts at 1 on every boot, so it cannot answer this
     * either. A client that cannot tell them apart is a client that helpfully
     * re-sends yesterday's numbers to a robot that just came up clean.
     *
     * <p>{@link java.util.Random}, not {@code UUID.randomUUID()} or
     * {@link java.security.SecureRandom}: those draw on the system entropy pool,
     * which on an embedded Linux target seconds after power-up is exactly when it
     * is thinnest, and a robot program that blocks during construction is a much
     * worse problem than a session id somebody could in principle predict. This
     * value guards nothing; it only has to differ between two starts.
     */
    public static final String SESSION_ID =
        Long.toHexString(new java.util.Random().nextLong());

    private TuningManifest() {}

    /** One registered tunable plus the plumbing to echo its applied value. */
    private static final class Entry {
        final TunableSpec spec;
        final DoubleSupplier number;  // null for BOOLEAN entries
        final BooleanSupplier flag;   // null for NUMBER entries
        DoublePublisher numberPublisher;
        BooleanPublisher flagPublisher;
        double lastNumber;
        boolean lastFlag;
        boolean published;
        /** True while the applied value differs from the value in the deployed code. */
        boolean overridden;

        Entry(TunableSpec spec, DoubleSupplier number, BooleanSupplier flag) {
            this.spec = spec;
            this.number = number;
            this.flag = flag;
        }
    }

    // LinkedHashMap: declaration order is the order a person reads the code in, so
    // it is also the least surprising order for a generated control panel.
    private static final Map<String, Entry> ENTRIES = new LinkedHashMap<>();

    private static boolean manifestDirty = true;
    private static boolean snapshotDirty = true;
    private static long revision = 0;

    private static NetworkTable table;
    private static StringPublisher manifestPublisher;
    private static IntegerPublisher revisionPublisher;
    private static StringPublisher snapshotPublisher;
    private static BooleanPublisher writablePublisher;
    private static BooleanPublisher tuningModePublisher;
    private static BooleanPublisher fmsPublisher;
    private static BooleanPublisher enabledPublisher;
    private static StringPublisher protocolPublisher;
    private static StringPublisher sessionPublisher;
    private static BooleanPublisher availablePublisher;
    private static BooleanPublisher compiledModePublisher;
    private static StringPublisher controlTopicPublisher;
    private static IntegerPublisher overridesPublisher;

    // Last published status, so a status topic is written on CHANGE rather than
    // fifty times a second forever.
    private static Boolean lastWritable;
    private static Boolean lastTuningMode;
    private static Boolean lastFms;
    private static Boolean lastEnabled;

    /** How many applied values currently differ from the deployed code. */
    private static int overrideCount;
    private static List<String> overrideKeys = List.of();
    private static int lastPublishedOverrides = -1;

    // ------------------------------------------------------------------
    // Registration (called from the tunable constructors)
    // ------------------------------------------------------------------

    /**
     * Registers a numeric tunable. {@code applied} must report the value the robot
     * is really using, post-clamp and post-freeze, which for
     * {@link LoggedTunableNumber} means its {@code get()}.
     *
     * <p>Re-registering a key REPLACES the previous entry rather than throwing. A
     * duplicate key is normally a copy-paste bug, but it is also what happens when
     * a test builds a second RobotContainer in one JVM, and a template that
     * crashed the test suite over that would be worse than one that keeps the
     * newest supplier and moves on.
     */
    public static void register(TunableSpec spec, DoubleSupplier applied) {
        put(new Entry(spec, applied, null));
    }

    /** Registers a boolean tunable. See {@link #register(TunableSpec, DoubleSupplier)}. */
    public static void register(TunableSpec spec, BooleanSupplier applied) {
        put(new Entry(spec, null, applied));
    }

    private static void put(Entry entry) {
        ENTRIES.put(entry.spec.key(), entry);
        manifestDirty = true;
        snapshotDirty = true;
    }

    /** The NT path a client reads to learn what the robot is actually using. */
    public static String appliedPath(String key) {
        return ROOT + "/" + RESERVED_PREFIX + "Applied/" + key;
    }

    // ------------------------------------------------------------------
    // Publishing (once per robot loop, from RobotContainer.periodic)
    // ------------------------------------------------------------------

    /**
     * Publishes the manifest, the status flags, and the applied value of every
     * tunable. Safe to call every loop and cheap when nothing changed: only the
     * topics whose value actually moved are written.
     */
    public static void periodic() {
        if (table == null) {
            open();
        }

        publishStatus();

        if (manifestDirty) {
            publishManifest();
            manifestDirty = false;
        }

        publishApplied();
        refreshOverrides();

        if (snapshotDirty) {
            publishSnapshot();
            snapshotDirty = false;
        }
    }

    private static void open() {
        table = NetworkTableInstance.getDefault().getTable(ROOT.substring(1));
        // NT4 hands a newly-subscribed client the latest value of every topic it
        // subscribes to, so a client that connects long after boot still receives
        // the manifest at once. That matters because the manifest changes exactly
        // once per power cycle: a client that only listened for updates would sit
        // and wait for a change that already happened.
        manifestPublisher = table.getStringTopic(RESERVED_PREFIX + "Manifest").publish();
        revisionPublisher = table.getIntegerTopic(RESERVED_PREFIX + "ManifestRevision").publish();
        snapshotPublisher = table.getStringTopic(RESERVED_PREFIX + "Snapshot").publish();
        writablePublisher = table.getBooleanTopic(RESERVED_PREFIX + "Status/Writable").publish();
        tuningModePublisher = table.getBooleanTopic(RESERVED_PREFIX + "Status/TuningMode").publish();
        fmsPublisher = table.getBooleanTopic(RESERVED_PREFIX + "Status/FmsAttached").publish();
        enabledPublisher = table.getBooleanTopic(RESERVED_PREFIX + "Status/Enabled").publish();
        // Held in a field, not dropped: an NT publisher un-publishes its topic
        // when it is closed or collected, and a version string nobody holds onto
        // is a version string that vanishes at the next GC.
        protocolPublisher = table.getStringTopic(RESERVED_PREFIX + "Status/Protocol").publish();
        protocolPublisher.set(PROTOCOL_VERSION);
        sessionPublisher = table.getStringTopic(RESERVED_PREFIX + "Status/SessionId").publish();
        sessionPublisher.set(SESSION_ID);
        overridesPublisher = table.getIntegerTopic(RESERVED_PREFIX + "Status/Overrides").publish();
        // The three facts about this BUILD, which cannot change while it is
        // running, so they are written once: whether a runtime switch exists at
        // all, where that switch starts on a fresh power-up, and the topic to
        // write to in order to move it. The last one exists so a client does not
        // have to hardcode a path that a later protocol version may move.
        availablePublisher =
            table.getBooleanTopic(RESERVED_PREFIX + "Status/TuningAvailable").publish();
        availablePublisher.set(TuningSwitch.isAvailable());
        compiledModePublisher =
            table.getBooleanTopic(RESERVED_PREFIX + "Status/CompiledTuningMode").publish();
        compiledModePublisher.set(LoggingConstants.TUNING_MODE);
        controlTopicPublisher =
            table.getStringTopic(RESERVED_PREFIX + "Status/ControlTopic").publish();
        controlTopicPublisher.set(TuningSwitch.controlTopic());
        // Into the log as well, so a .wpilog can be matched to the session a
        // client was talking to when somebody asks which numbers were live.
        Logger.recordOutput("Tuning/SessionId", SESSION_ID);
    }

    private static void publishStatus() {
        boolean fms = DriverStation.isFMSAttached();
        boolean enabled = DriverStation.isEnabled();
        // The switch POSITION, which is what the protocol calls TuningMode: it
        // used to be a constant compiled into the deployed code and is now a
        // runtime switch, so that a tuning session no longer costs a redeploy.
        boolean tuningMode = TuningSwitch.isRequested();
        // The SAME condition the tunables themselves apply, computed once and
        // published so a client can gray its whole panel out instead of guessing.
        // Still exactly "TuningMode AND NOT FmsAttached", so a client written
        // against 1.0 needs no change. It is published, never consumed: nothing on
        // the robot reads this topic back, so a client (or anything else) writing
        // to it changes nothing. The switch itself is the one reserved topic that
        // IS read, and it lives under _Control/ to keep that distinction visible.
        boolean writable = TuningSwitch.isEnabled();

        if (lastFms == null || lastFms != fms) {
            fmsPublisher.set(fms);
            lastFms = fms;
        }
        if (lastEnabled == null || lastEnabled != enabled) {
            enabledPublisher.set(enabled);
            lastEnabled = enabled;
        }
        if (lastWritable == null || lastWritable != writable) {
            writablePublisher.set(writable);
            lastWritable = writable;
        }
        if (lastTuningMode == null || lastTuningMode != tuningMode) {
            tuningModePublisher.set(tuningMode);
            lastTuningMode = tuningMode;
        }
    }

    private static void publishManifest() {
        revision++;
        String json = toJson();
        manifestPublisher.set(json);
        revisionPublisher.set(revision);
        // Also into the log, so a match log answers "what was tunable, and inside
        // what bounds, on the code that was running?" months later. Recorded only
        // when it changes; AdvantageScope handles a sparsely-written field fine.
        Logger.recordOutput("Tuning/Manifest", json);
        Logger.recordOutput("Tuning/ManifestRevision", revision);
    }

    /** The manifest as a JSON document. See TUNING-PROTOCOL.md for the schema. */
    public static String toJson() {
        StringBuilder out = new StringBuilder(1024);
        out.append("{\"protocol\":\"").append(PROTOCOL_VERSION).append("\",");
        out.append("\"revision\":").append(revision).append(',');
        out.append("\"root\":\"").append(ROOT).append("\",");
        // The COMPILED constant, not the live switch: this document is published
        // once per boot, so a value that moves at runtime would be a lie the
        // moment somebody flipped the switch. The live answer is
        // /Tuning/_Status/TuningMode, and "switchable" is here to tell a client
        // built against 1.0 that it must go and read it.
        out.append("\"tuningMode\":").append(LoggingConstants.TUNING_MODE).append(',');
        out.append("\"tuningAvailable\":").append(TuningSwitch.isAvailable()).append(',');
        out.append("\"switchable\":").append(TuningSwitch.isAvailable()).append(',');
        out.append("\"controlTopic\":\"").append(TuningSwitch.controlTopic()).append("\",");
        out.append("\"entries\":[");
        boolean first = true;
        for (Entry entry : ENTRIES.values()) {
            if (!first) {
                out.append(',');
            }
            first = false;
            entry.spec.appendJson(out);
        }
        out.append("]}");
        return out.toString();
    }

    private static void publishApplied() {
        for (Entry entry : ENTRIES.values()) {
            if (entry.number != null) {
                double value = entry.number.getAsDouble();
                if (!entry.published || value != entry.lastNumber) {
                    if (entry.numberPublisher == null) {
                        entry.numberPublisher = NetworkTableInstance.getDefault()
                            .getDoubleTopic(appliedPath(entry.spec.key())).publish();
                    }
                    entry.numberPublisher.set(value);
                    // Into the log too. AdvantageKit already records the REQUEST
                    // (as /NetworkInputs/Tuning/<key>, because the request topic is
                    // a dashboard input), and the request is exactly the wrong
                    // number to have in a post-match investigation: it is what
                    // somebody asked for, and the two differ precisely when a
                    // clamp, a lockout or an enabled-freeze did something the
                    // driver did not expect.
                    Logger.recordOutput("Tuning/Applied/" + entry.spec.key(), value);
                    entry.lastNumber = value;
                    entry.published = true;
                    snapshotDirty = true;
                }
            } else {
                boolean value = entry.flag.getAsBoolean();
                if (!entry.published || value != entry.lastFlag) {
                    if (entry.flagPublisher == null) {
                        entry.flagPublisher = NetworkTableInstance.getDefault()
                            .getBooleanTopic(appliedPath(entry.spec.key())).publish();
                    }
                    entry.flagPublisher.set(value);
                    Logger.recordOutput("Tuning/Applied/" + entry.spec.key(), value);
                    entry.lastFlag = value;
                    entry.published = true;
                    snapshotDirty = true;
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // "The robot is not running what the code says, and here is the list"
    // ------------------------------------------------------------------

    /**
     * Recomputes which applied values differ from the deployed code, announces
     * every crossing on the driver station, and keeps the count the dashboard
     * shows.
     *
     * <p>This is the answer to the single risk live tuning introduces. A robot
     * behaving differently from the code sitting open in front of you, with
     * nothing anywhere saying so, is the most expensive kind of bug: it survives a
     * rebuild, it survives a fresh pair of eyes, and at an event it survives right
     * up to the match it loses. So a value leaving its deployed default is a
     * driver station line naming the key, what it is now and what the code says;
     * the same value crossing back is another one; and the running count is
     * published for the dashboard and recorded every loop, so a match log answers
     * the question by itself months later.
     *
     * <p>A value stays overridden after live tuning is switched off, and after an
     * FMS forces it off. That is deliberate and it is what the protocol promises:
     * a team that tuned a gain in the pit and drove onto the field plays the match
     * with the gain they tuned, not with a number that changed under them at the
     * worst possible moment. It is also exactly why this count keeps being
     * published while the switch is off.
     */
    private static void refreshOverrides() {
        int count = 0;
        List<String> keys = new ArrayList<>();
        for (Entry entry : ENTRIES.values()) {
            boolean isNumber = entry.number != null;
            // published guards the first loop, before any applied value has been
            // read: an unread entry has a meaningless lastNumber/lastFlag, and
            // announcing an override for it would be noise on every single boot.
            boolean over = entry.published && (isNumber
                ? entry.lastNumber != entry.spec.defaultValue()
                : entry.lastFlag != entry.spec.defaultAsBoolean());
            if (over != entry.overridden) {
                entry.overridden = over;
                String live = isNumber
                    ? Double.toString(entry.lastNumber) : Boolean.toString(entry.lastFlag);
                String deployed = isNumber
                    ? Double.toString(entry.spec.defaultValue())
                    : Boolean.toString(entry.spec.defaultAsBoolean());
                DriverStation.reportWarning(over
                    ? "[Tuning] " + entry.spec.key() + " is now " + live + ", which is NOT what "
                        + "the deployed code says (" + deployed + "). It reverts at the next "
                        + "reboot; /Tuning/_Snapshot lists every value that has moved."
                    : "[Tuning] " + entry.spec.key() + " is back to the deployed value "
                        + deployed + ".",
                    false);
            }
            if (over) {
                count++;
                keys.add(entry.spec.key());
            }
        }

        if (count != lastPublishedOverrides) {
            lastPublishedOverrides = count;
            overridesPublisher.set(count);
        }
        if (!keys.equals(overrideKeys)) {
            overrideKeys = List.copyOf(keys);
            Logger.recordOutput("Tuning/OverriddenKeys", overrideKeys.toArray(new String[0]));
        }
        overrideCount = count;
        // Recorded EVERY loop, unlike everything else here, which is written only
        // when it changes. These two are where a post-match investigation starts,
        // and a field that is present on every sample cannot be missed by somebody
        // scrubbing a log to the wrong timestamp.
        Logger.recordOutput("Tuning/OverrideCount", count);
        Logger.recordOutput("Tuning/Enabled", TuningSwitch.isEnabled());
    }

    /** How many applied values currently differ from the deployed code. */
    public static int getOverrideCount() {
        return overrideCount;
    }

    /** The keys of those values, in declaration order. Never null. */
    public static List<String> getOverriddenKeys() {
        return overrideKeys;
    }

    /**
     * The bridge from a live value to a committed constant, and the reason a live
     * edit being lost at the next reboot is acceptable rather than infuriating.
     *
     * <p>It is TEXT, on purpose. Nothing here edits Java. A tool that rewrote
     * Constants.java from a dashboard would put values into source control that no
     * human read, reviewed, or was even in the room for, and it would do it on the
     * robot, at an event, minutes before a match. Instead the robot writes down
     * exactly what it is using and where the permanent copy of each number lives,
     * a person reads it, and a person makes the edit and redeploys. The list also
     * reaches the match log, so a team that packed up without copying it can still
     * recover the numbers afterward.
     */
    private static void publishSnapshot() {
        StringBuilder out = new StringBuilder(512);
        out.append("# Tuning snapshot: live values that DIFFER from the deployed code.\n");
        out.append("# Paste each number into the named constant in Constants.java, redeploy,\n");
        out.append("# and switch live tuning back OFF. Nothing on the robot\n");
        out.append("# edits Java for you, and nothing here survives a reboot.\n");

        int changed = 0;
        for (Entry entry : ENTRIES.values()) {
            TunableSpec spec = entry.spec;
            String value;
            if (entry.number != null) {
                if (entry.lastNumber == spec.defaultValue()) {
                    continue;
                }
                value = Double.toString(entry.lastNumber);
            } else {
                if (entry.lastFlag == spec.defaultAsBoolean()) {
                    continue;
                }
                value = Boolean.toString(entry.lastFlag);
            }
            changed++;
            out.append(spec.key()).append(" = ").append(value);
            if (!spec.constant().isEmpty()) {
                out.append("   -> ").append(spec.constant());
            }
            out.append("   (deployed ");
            out.append(entry.number != null
                ? Double.toString(spec.defaultValue())
                : Boolean.toString(spec.defaultAsBoolean()));
            out.append(")\n");
        }
        if (changed == 0) {
            out.append("(nothing has been changed; the robot is running the deployed values)\n");
        }

        String text = out.toString();
        snapshotPublisher.set(text);
        Logger.recordOutput("Tuning/Snapshot", text);
    }
}
