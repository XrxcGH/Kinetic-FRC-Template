package frc.robot.auto;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import com.pathplanner.lib.path.PathPlannerPath;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.util.TuningManifest;

/**
 * Lets a team change what autonomous DOES, at an event, without a laptop, a
 * rebuild or a redeploy.
 *
 * <h2>The problem</h2>
 * An auto lives in a {@code .auto} file that ships with the code. Changing what
 * it does, or the order of two steps after watching a practice match, means
 * editing a file on a laptop, rebuilding and redeploying. Between two matches
 * that loop is too slow to use, so in practice teams do not change their auto,
 * and a strategy decision quietly becomes a programming decision made in
 * November. This class makes a routine an ordered list of steps that a person can
 * retype in the pit in thirty seconds, out of the paths and actions the robot
 * already has.
 *
 * <h2>What it is not</h2>
 * It is an ADDITION, not a replacement. The existing chooser still lists every
 * {@code .auto} and every Choreo trajectory, still defaults to "None", and behaves
 * exactly as it did. The composed routine is one more option in that same chooser,
 * and the option is not even offered until somebody has composed something, so a
 * team that ignores this feature sees the chooser they saw before. There is
 * deliberately no second "use the composed routine" switch anywhere: two controls
 * that can disagree about what autonomous will do is a worse failure than
 * anything this feature fixes.
 *
 * <h2>NetworkTables surface</h2>
 * <pre>
 *   /Auto/Composer/Steps          the REQUEST. Read/write, one step per line.
 *   /Auto/_Composed/Accepted      the ANSWER: the routine the robot has taken.
 *   /Auto/_Composed/Valid         true when it will actually run.
 *   /Auto/_Composed/StepCount     how many steps it has.
 *   /Auto/_Composed/Report        plain English: the steps, and what is wrong.
 *   /Auto/_Available/Paths        every PathPlanner path deployed on this robot.
 *   /Auto/_Available/Choreo       every Choreo trajectory deployed on this robot.
 *   /Auto/_Available/Actions      every action, with the parameters it takes.
 *   /Auto/_Catalog                the same three lists as JSON, with descriptions.
 *   /Auto/_CatalogRevision        bumps whenever _Catalog changes.
 *   /Auto/_Status/Writable        false = edits are being ignored right now.
 *   /Auto/_Status/Reason          why, in words, when Writable is false.
 *   /Auto/_Status/Selected        true when the chooser is set to this routine.
 *   /Auto/_Status/Saved           true when it will survive a power cycle.
 *   /Auto/_Status/Protocol        protocol version string.
 *   /Auto/_Status/SessionId       new every time the robot code starts.
 *   /Auto/_Status/ComposerAvailable  false = this build has the feature compiled out.
 * </pre>
 *
 * The request/answer split, the {@code _} prefix for protocol topics, and the
 * "only the answer means anything" rule are all borrowed from TUNING-PROTOCOL.md,
 * because a team that has learned one of these has learned the other.
 *
 * <h2>The safety rules, which are the point</h2>
 * <ol>
 *   <li><b>An attached FMS freezes the routine.</b> Edits are read and DISCARDED,
 *       never queued, and the request topic is forced back to what the robot has
 *       accepted so the dashboard shows what will actually run. The routine that
 *       was validated in the pit is the routine that runs in the match.
 *   <li><b>Nothing is accepted while the robot is enabled.</b> An edit typed
 *       mid-run is held and applied at the next disable, exactly like a tunable
 *       marked unsafe while enabled. A routine cannot change underneath a running
 *       auto.
 *   <li><b>Every action parameter is clamped by the ROBOT.</b> See
 *       {@link AutoAction#build(double[])}. A client that sends 900 seconds
 *       reaches nothing with it.
 *   <li><b>Validation happens while disabled, and it is loud.</b> An unknown name,
 *       a path that is not deployed, a path that will not parse, or an empty
 *       routine is on the dashboard before the match. A routine that is not valid
 *       runs NOTHING rather than running part of itself.
 *   <li><b>Composing cannot move the robot.</b> Nothing here schedules a command.
 *       The routine becomes a command in one place ({@link #getAutonomousCommand()})
 *       and is scheduled in one place ({@code Robot.autonomousInit}).
 *   <li><b>The default state is off.</b> A robot with no composed routine has no
 *       extra chooser option and behaves exactly as it did before.
 * </ol>
 */
public final class AutoComposer {

    /**
     * The hard override, the twin of {@code LoggingConstants.TUNING_AVAILABLE}.
     *
     * <p>False removes the feature from the build: no topics are published except
     * the one that says so, the routine file is never read, and
     * {@link #getAutonomousCommand()} refuses. Set it false for a competition
     * build if you want "autonomous is what we deployed" to be a property of the
     * code rather than of somebody remembering not to touch it.
     *
     * <p>It is true by default, which is safe because it grants no capability by
     * itself: an available composer with no routine composed adds no chooser
     * option and changes no behavior. See {@link #hasRoutine()}.
     */
    public static final boolean AVAILABLE = true;

    /** The NT table everything here lives under. */
    public static final String ROOT = "/Auto";

    /** Bump MINOR for an additive change, MAJOR when an existing key changes meaning. */
    public static final String PROTOCOL_VERSION = "frc-auto/1.0";

    /** The one topic the robot READS. Everything else under {@link #ROOT} is published. */
    public static final String STEPS_KEY = ROOT + "/Composer/Steps";

    /** The chooser entry that selects the composed routine. Added only once one exists. */
    public static final String OPTION_NAME = "Composed Routine";

    /**
     * Where a composed routine is remembered, and the answer to "the team composed
     * it in the pit and the robot was power cycled before the match".
     *
     * <h3>Where</h3>
     * {@code Filesystem.getOperatingDirectory()}, which is {@code /home/lvuser} on
     * a roboRIO: the controller's flash, next to the deployed jar. It therefore
     * survives a power cycle, a code restart, and a redeploy, since deploying
     * replaces the jar and the deploy directory and does not touch this file. That
     * is the whole requirement. A routine that evaporated when somebody switched
     * the robot off would be a feature teams could not trust, and a feature teams
     * cannot trust is one they do not use.
     *
     * <h3>What happens when it is not available</h3>
     * <b>Nothing is written on a laptop.</b> Not in simulation, not in a unit test,
     * not in replay: the operating directory there is the project folder, and a
     * template that drops a state file into somebody's source tree, or that lets
     * one test run change the next, is worse than one that forgets. A routine
     * composed in simulation lives in memory for that run.
     *
     * <p><b>On a real robot, a write that fails is not fatal.</b> The routine still
     * works for this power cycle. {@code _Status/Saved} goes false,
     * {@link #saveNote()} says why in words, and the Dashboard raises an alert, so
     * the team finds out in the pit rather than discovering it after the robot is
     * power cycled and the routine is gone. Reading works the same way: a file
     * that is missing, unreadable, or too long is treated as no routine at all,
     * which is the safe end of that question.
     *
     * <p>Note what is NOT persisted: the chooser SELECTION. A rebooted robot comes
     * up with the routine it was composed with, and with the chooser back at its
     * default, because "which auto are we running" is a decision somebody makes at
     * the field and confirms on the driver station, every match.
     */
    private static final String FILE_NAME = "composed-auto.txt";

    /** What {@link #saveNote()} says on a laptop, where nothing is ever written. */
    private static final String SIMULATION_NOTE =
        "This is a simulation, so the composed routine is only in memory and is gone when this "
            + "program stops. On a real robot it is written to " + FILE_NAME + " and survives a "
            + "power cycle.";

    private final AutoCatalog catalog = new AutoCatalog();

    /** The request channel, and an AdvantageKit dashboard input, so replay sees it. */
    private LoggedNetworkString stepsInput;

    /** The routine the robot has taken, compiled and checked. Never null. */
    private AutoRoutine accepted = AutoRoutine.EMPTY;
    /** Its text, kept separately so an unchanged request is cheap to detect. */
    private String acceptedText = "";

    private boolean started;
    /**
     * Bumped every time a routine is accepted, so a cached view of it (the field
     * preview in Dashboard, via RobotContainer) can tell "the same routine" from "a
     * different routine that happens to have the same number of steps".
     */
    private int routineRevision;
    private boolean saved;
    private String saveNote = "";
    /**
     * Why the routine file could not be used at boot, in words, or empty.
     *
     * <p>Kept rather than only logged because "the routine you composed did not
     * come back" is something a team has to learn in the pit, from an alert, and
     * not by watching autonomous do nothing.
     */
    private String bootReadNote = "";
    private boolean selected;
    private boolean writable;
    private String reason = "";

    // Edge tracking, so every announcement below is one driver station line per
    // event rather than fifty a second.
    private boolean lockoutAnnounced;
    private Boolean lastAnnouncedSelected;
    private Boolean lastAnnouncedValid;

    private NetworkTable table;
    private StringPublisher catalogPublisher;
    private IntegerPublisher catalogRevisionPublisher;
    private StringArrayPublisher pathsPublisher;
    private StringArrayPublisher choreoPublisher;
    private StringArrayPublisher actionsPublisher;
    private StringPublisher acceptedPublisher;
    private BooleanPublisher validPublisher;
    private IntegerPublisher stepCountPublisher;
    private StringPublisher reportPublisher;
    private BooleanPublisher writablePublisher;
    private StringPublisher reasonPublisher;
    private BooleanPublisher selectedPublisher;
    private BooleanPublisher savedPublisher;
    private StringPublisher protocolPublisher;
    private StringPublisher sessionPublisher;
    private BooleanPublisher availablePublisher;

    // Last published value of each status topic, so a topic is written on CHANGE.
    private Boolean lastWritable;
    private Boolean lastSelected;
    private Boolean lastSaved;
    private String lastReason;

    /**
     * Adds an action a routine may use. Call from {@code RobotContainer}'s
     * constructor, next to {@code registerNamedCommands()}, so both lists of names
     * a person can use live in one place.
     */
    public void register(AutoAction action) {
        catalog.register(action);
    }

    /** Everything this robot can be told to do, for a client building a step picker. */
    public AutoCatalog catalog() {
        return catalog;
    }

    // ==================================================================
    // Per-loop
    // ==================================================================

    /**
     * Reads the request topic, applies the lockouts, validates, and publishes.
     * Call once per loop from {@code RobotContainer.periodic()}, passing whether
     * the auto chooser currently points at {@link #OPTION_NAME}.
     *
     * <p>Cheap when nothing changed: the routine is recompiled only when the text
     * actually differs from what was accepted, and status topics are written only
     * when their value moves.
     *
     * <p>This method never schedules anything and never commands a mechanism. It
     * reads a string, parses it, reads some files, and writes some topics.
     */
    public void periodic(boolean chooserSelected) {
        if (!AVAILABLE) {
            publishUnavailable();
            return;
        }
        if (!started) {
            start();
        }
        selected = chooserSelected;

        String requested = stepsInput.get();
        boolean fms = DriverStation.isFMSAttached();
        boolean enabled = DriverStation.isEnabled();

        if (fms) {
            // ================= THE MOST IMPORTANT LINES HERE =================
            // On a field the routine is frozen at whatever was validated before the
            // robot got there. An edit is not held, not queued, and not applied at
            // the next disable: it is erased, and the request topic is put back to
            // the accepted text so that what somebody reads on the dashboard is
            // what the robot will actually drive. A value left standing in the
            // topic must not be able to spring to life the instant the FMS lets go.
            writable = false;
            reason = "an FMS is attached, so the routine is frozen at what was validated";
            if (!requested.equals(acceptedText) && !Logger.hasReplaySource()) {
                stepsInput.set(acceptedText);
                if (!lockoutAnnounced) {
                    lockoutAnnounced = true;
                    DriverStation.reportWarning("[Auto] An FMS is attached, so the composed "
                        + "routine cannot be changed. The edit was discarded and the robot is "
                        + "keeping the routine it validated in the pit.", false);
                }
            }
        } else if (enabled) {
            // Held, not discarded, and for the same reason a current limit is held
            // rather than discarded: the person meant it, they just picked a moment
            // when applying it would change what a running mechanism is doing. A
            // routine that changed underneath a running auto would be unexplainable
            // afterward from either the code or the text.
            writable = false;
            reason = "the robot is enabled. This edit takes effect at the next disable.";
            lockoutAnnounced = false;
        } else {
            writable = true;
            reason = "";
            lockoutAnnounced = false;
            if (!requested.equals(acceptedText)) {
                accept(requested, true);
            }
        }

        publishStatus();
        announceSelection();
    }

    /**
     * Opens the topics and takes the routine the robot BOOTED with.
     *
     * <p>That first acceptance deliberately ignores the FMS and enabled gates
     * above, because it is not an edit: it is the state of the robot as it came
     * up. A robot rebooted in the queue with the field already attached must come
     * back with the routine its team composed, or the persistence is worthless in
     * the one situation it exists for.
     *
     * <p>It is taken from the request topic rather than straight from the file so
     * that the value is an AdvantageKit dashboard INPUT, which means a replayed
     * log reproduces the routine that actually ran. A file on a laptop is not in
     * the log and would replay as nothing.
     */
    private void start() {
        started = true;
        table = NetworkTableInstance.getDefault().getTable(ROOT.substring(1));

        String restored = readRoutineFile();
        stepsInput = new LoggedNetworkString(STEPS_KEY, restored);

        catalogPublisher = table.getStringTopic("_Catalog").publish();
        catalogRevisionPublisher = table.getIntegerTopic("_CatalogRevision").publish();
        pathsPublisher = table.getStringArrayTopic("_Available/Paths").publish();
        choreoPublisher = table.getStringArrayTopic("_Available/Choreo").publish();
        actionsPublisher = table.getStringArrayTopic("_Available/Actions").publish();
        acceptedPublisher = table.getStringTopic("_Composed/Accepted").publish();
        validPublisher = table.getBooleanTopic("_Composed/Valid").publish();
        stepCountPublisher = table.getIntegerTopic("_Composed/StepCount").publish();
        reportPublisher = table.getStringTopic("_Composed/Report").publish();
        writablePublisher = table.getBooleanTopic("_Status/Writable").publish();
        reasonPublisher = table.getStringTopic("_Status/Reason").publish();
        selectedPublisher = table.getBooleanTopic("_Status/Selected").publish();
        savedPublisher = table.getBooleanTopic("_Status/Saved").publish();
        // Held in fields, never dropped: an NT publisher un-publishes its topic when
        // it is closed or collected, so a value nobody holds onto vanishes at the
        // next GC. Same reason TuningManifest keeps its protocol publisher.
        protocolPublisher = table.getStringTopic("_Status/Protocol").publish();
        protocolPublisher.set(PROTOCOL_VERSION);
        availablePublisher = table.getBooleanTopic("_Status/ComposerAvailable").publish();
        availablePublisher.set(true);
        sessionPublisher = table.getStringTopic("_Status/SessionId").publish();
        // The SAME token the tuning protocol publishes, because it answers the same
        // question ("is this the robot code I was talking to a minute ago, or did it
        // restart?") and two different answers to one question is how a client ends
        // up believing both.
        sessionPublisher.set(TuningManifest.SESSION_ID);

        publishCatalog();

        // Persist this first acceptance ONLY when it is not simply the file being
        // read straight back, which it normally is. The exception is a value that
        // was already sitting in the topic when this ran (a client that connected
        // before the first loop, or a replayed log): that text has never been in
        // the file, so it is a real edit and is written like one.
        String booted = stepsInput.get();
        accept(booted, !booted.equals(restored));
    }

    /**
     * Takes a routine, validates it, publishes it, and either writes it down or
     * records how well it is already remembered.
     *
     * @param persist false for the routine the robot BOOTED with, because that
     *     text came out of the file and writing it back is not the no-op it looks
     *     like. A read that fails for ANY reason yields an empty string, an empty
     *     routine saves as "delete the file", and so a file that could not be read
     *     once would be gone forever. A transient problem must not destroy the
     *     routine it could not read.
     */
    private void accept(String text, boolean persist) {
        acceptedText = text;
        boolean hadOne = !accepted.isEmpty();
        accepted = AutoRoutine.compile(text, catalog);
        routineRevision++;
        if (persist) {
            save(text);
        } else {
            noteRestored(text);
        }

        // The full report to the console (it is several lines and belongs in the
        // log), one line to the driver station (which is a scrolling list, and a
        // multi-line entry there buries everything else).
        System.out.println("[Auto] " + accepted.report());
        if (accepted.isEmpty()) {
            if (hadOne) { // at every start of the code there is none, and nobody cleared it
                DriverStation.reportWarning("[Auto] The composed routine was cleared. The auto "
                    + "chooser is unaffected.", false);
            }
        } else if (accepted.isValid()) {
            DriverStation.reportWarning("[Auto] Composed routine accepted: " + accepted.stepCount()
                + " step(s). It runs only if you select \"" + OPTION_NAME + "\" in the auto "
                + "chooser. See " + ROOT + "/_Composed/Report.", false);
        } else {
            DriverStation.reportError("[Auto] The composed routine has "
                + accepted.problems().size() + " problem(s) and WILL NOT RUN. First: "
                + accepted.problems().get(0), false);
        }

        acceptedPublisher.set(acceptedText);
        validPublisher.set(accepted.isValid());
        stepCountPublisher.set(accepted.stepCount());
        reportPublisher.set(accepted.report());
        Logger.recordOutput("Auto/Composed/Accepted", acceptedText);
        Logger.recordOutput("Auto/Composed/Valid", accepted.isValid());
        Logger.recordOutput("Auto/Composed/StepCount", accepted.stepCount());
        Logger.recordOutput("Auto/Composed/Report", accepted.report());
    }

    private void publishCatalog() {
        catalogPublisher.set(catalog.toJson());
        catalogRevisionPublisher.set(catalog.revision());
        pathsPublisher.set(catalog.pathNames().toArray(new String[0]));
        choreoPublisher.set(catalog.choreoNames().toArray(new String[0]));
        actionsPublisher.set(catalog.actionSignatures().toArray(new String[0]));
        // Into the log as well, so a match log answers "what steps did this robot
        // have, on the code that was running" months later.
        Logger.recordOutput("Auto/Catalog", catalog.toJson());
        if (!catalog.unusableFiles().isEmpty()) {
            DriverStation.reportWarning("[Auto] These deployed files cannot be used in a composed "
                + "routine because their names contain one of " + AutoRoutine.RESERVED_CHARACTERS
                + ", which the routine grammar uses as punctuation: "
                + String.join(", ", catalog.unusableFiles()) + ". Rename them to use them.", false);
        }
    }

    private void publishStatus() {
        if (lastWritable == null || lastWritable != writable) {
            lastWritable = writable;
            writablePublisher.set(writable);
        }
        if (lastReason == null || !lastReason.equals(reason)) {
            lastReason = reason;
            reasonPublisher.set(reason);
        }
        if (lastSelected == null || lastSelected != selected) {
            lastSelected = selected;
            selectedPublisher.set(selected);
        }
        if (lastSaved == null || lastSaved != saved) {
            lastSaved = saved;
            savedPublisher.set(saved);
        }
    }

    /**
     * One driver station line when the answer to "what will autonomous do" changes.
     *
     * <p>Selecting a composed routine means the robot is about to do something that
     * is not in any file a programmer can open, so it says so once, out loud, with
     * the step count. The louder case is a routine that is selected and will not
     * run: that is an error, every time it becomes true, because the alternative is
     * a team finding out at second zero of a match.
     */
    private void announceSelection() {
        boolean valid = accepted.isValid();
        boolean changed = lastAnnouncedSelected == null || lastAnnouncedSelected != selected
            || lastAnnouncedValid == null || lastAnnouncedValid != valid;
        if (!changed) {
            return;
        }
        lastAnnouncedSelected = selected;
        lastAnnouncedValid = valid;
        if (!selected) {
            return;
        }
        if (valid) {
            DriverStation.reportWarning("[Auto] Autonomous is set to the COMPOSED routine ("
                + accepted.stepCount() + " steps), not a .auto file. " + ROOT
                + "/_Composed/Report lists exactly what it will do.", false);
        } else {
            DriverStation.reportError("[Auto] The COMPOSED routine is selected and it WILL NOT "
                + "RUN. Autonomous will do nothing. See " + ROOT + "/_Composed/Report.", false);
        }
    }

    /** The only topic published when the feature is compiled out, so a client is not left guessing. */
    private void publishUnavailable() {
        if (started) {
            return;
        }
        started = true;
        table = NetworkTableInstance.getDefault().getTable(ROOT.substring(1));
        availablePublisher = table.getBooleanTopic("_Status/ComposerAvailable").publish();
        availablePublisher.set(false);
        protocolPublisher = table.getStringTopic("_Status/Protocol").publish();
        protocolPublisher.set(PROTOCOL_VERSION);
    }

    // ==================================================================
    // What the rest of the robot asks this class
    // ==================================================================

    /** True when this build has the composer at all. See {@link #AVAILABLE}. */
    public boolean isAvailable() {
        return AVAILABLE;
    }

    /**
     * True once somebody has composed something, valid or not.
     *
     * <p>RobotContainer adds the chooser option the first time this goes true, and
     * never before, which is what "a team that ignores this feature sees no
     * difference" means in practice. It stays true for an invalid routine on
     * purpose: an option that quietly disappeared when a routine broke would hide
     * the very problem the report is trying to show.
     */
    public boolean hasRoutine() {
        return AVAILABLE && !acceptedText.isBlank();
    }

    /** True when the accepted routine will actually run. */
    public boolean isValid() {
        return accepted.isValid();
    }

    /** How many steps the accepted routine has. */
    public int stepCount() {
        return accepted.stepCount();
    }

    /** Changes every time a different routine is accepted. See the field's comment. */
    public int routineRevision() {
        return routineRevision;
    }

    /** The plain-English report: the steps, the problems, and the warnings. */
    public String report() {
        return accepted.report();
    }

    /** The first problem, for an alert that has one line to work with. Empty when valid. */
    public String firstProblem() {
        return accepted.problems().isEmpty() ? "" : accepted.problems().get(0);
    }

    /**
     * One line saying why the accepted routine will not run. Empty when it will.
     *
     * <p>Not the same question as {@link #firstProblem()}, because a routine of
     * nothing but comments and blank lines has no steps AND no problems: it will
     * not run, and there is no first problem to name. Answering that here rather
     * than at each alert is the difference between a dashboard that says "cannot
     * be selected until it is fixed:" and stops, and one that says what to do.
     */
    public String whyNotValid() {
        if (accepted.isValid()) {
            return "";
        }
        return accepted.problems().isEmpty()
            ? "it has no steps. Write at least one, or clear it entirely."
            : accepted.problems().get(0);
    }

    /** True when the accepted routine will survive a power cycle. See {@link #FILE_NAME}. */
    public boolean isSaved() {
        return saved;
    }

    /** Why it will not survive a power cycle, in words. Empty when there is nothing to say. */
    public String saveNote() {
        return saveNote;
    }

    /** True when the chooser currently points at the composed routine. */
    public boolean isSelected() {
        return selected;
    }

    /**
     * The composed routine's paths, in order, for the disabled-mode field preview
     * and the start-pose seed. Empty unless the routine is valid.
     */
    public List<PathPlannerPath> paths() {
        return accepted.paths();
    }

    /**
     * A FRESH command for the accepted routine, or one that does nothing.
     *
     * <p>Called from {@code RobotContainer.getAutonomousCommand()} on every
     * autonomous enable. Validity is re-checked here rather than trusted from the
     * disabled-mode pass, because this is the last moment before the robot moves
     * and the check costs nothing.
     */
    public Command getAutonomousCommand() {
        if (!AVAILABLE) {
            DriverStation.reportError("[Auto] The composed routine was selected, but this build "
                + "has AutoComposer.AVAILABLE set false. Autonomous will do nothing.", false);
            return Commands.none();
        }
        if (!accepted.isValid()) {
            DriverStation.reportError("[Auto] The composed routine will not run"
                + (accepted.isEmpty() ? " because it is empty." : ": " + firstProblem())
                + " Autonomous will do nothing.", false);
            return Commands.none();
        }
        try {
            return accepted.toCommand();
        } catch (Exception ex) {
            // Validation proved every step resolves, so the only thing left that can
            // throw here is the drivetrain: AutoBuilder refuses to build a path
            // command when it was never configured, which happens when
            // Swerve.configureAutoBuilder caught an error building the in-code
            // PathPlanner config (it no longer reads deploy/pathplanner/settings.json).
            // Whatever it is, an
            // exception thrown out of autonomousInit takes the whole robot program
            // with it, and standing still is the better failure.
            DriverStation.reportError("[Auto] Failed to build the composed routine, so "
                + "autonomous will do nothing: " + ex, ex.getStackTrace());
            return Commands.none();
        }
    }

    // ==================================================================
    // Remembering the routine across a power cycle. See FILE_NAME.
    // ==================================================================

    /** The routine file, or null on any laptop, where nothing is written at all. */
    private static Path routineFile() {
        return RobotBase.isReal()
            ? Path.of(Filesystem.getOperatingDirectory().getPath(), FILE_NAME) : null;
    }

    /** The remembered routine, or an empty string for every reason it cannot be had. */
    private String readRoutineFile() {
        Path file = routineFile();
        if (file == null || !Files.exists(file)) {
            return "";
        }
        try {
            String text = Files.readString(file, StandardCharsets.UTF_8);
            if (text.length() > AutoRoutine.MAX_CHARACTERS) {
                // Not something this class ever wrote, so it is a file somebody
                // else put there. Refusing it is the safe branch, and saying so is
                // better than a validation report about a routine nobody composed.
                bootReadNote = file + " is longer than " + AutoRoutine.MAX_CHARACTERS
                    + " characters, so no composed routine was restored. Nothing here ever wrote "
                    + "a file that long. The file was left alone.";
                DriverStation.reportWarning("[Auto] " + bootReadNote, false);
                return "";
            }
            return text;
        } catch (Exception ex) {
            // The file is LEFT ALONE, deliberately. See accept(String, boolean):
            // treating an unreadable file as "no routine" and then saving that
            // over it would turn one bad read into a routine nobody gets back.
            bootReadNote = "Could not read " + file + " (" + ex.getMessage() + "), so the "
                + "composed routine was NOT restored. The file was left alone and the auto "
                + "chooser is unaffected. Compose the routine again if you need it.";
            DriverStation.reportWarning("[Auto] " + bootReadNote, false);
            return "";
        }
    }

    /**
     * Records how well the routine the robot BOOTED with is remembered, without
     * writing anything. The same three answers {@link #save} produces, reached by
     * reading instead of writing.
     */
    private void noteRestored(String text) {
        if (routineFile() == null) {
            saved = false;
            saveNote = text.isBlank() ? "" : SIMULATION_NOTE;
            return;
        }
        // A file that could not be read is still sitting on the robot untouched,
        // and the team needs to know their routine did not come back BEFORE they
        // walk to the field assuming it did.
        saved = bootReadNote.isEmpty();
        saveNote = bootReadNote;
    }

    /** Writes the routine, or records in {@link #saveNote()} exactly why it did not. */
    private void save(String text) {
        Path file = routineFile();
        if (file == null) {
            saved = false;
            saveNote = text.isBlank() ? "" : SIMULATION_NOTE;
            return;
        }
        try {
            if (text.isBlank()) {
                Files.deleteIfExists(file);
                saved = true;
                saveNote = "";
                return;
            }
            Files.writeString(file, text, StandardCharsets.UTF_8);
            saved = true;
            saveNote = "";
        } catch (Exception ex) {
            saved = false;
            saveNote = "Could not write " + file + " (" + ex.getMessage() + "). The composed "
                + "routine works right now but will be GONE after the next power cycle. Write "
                + "the steps down before you switch the robot off.";
            DriverStation.reportError("[Auto] " + saveNote, false);
        }
    }
}
