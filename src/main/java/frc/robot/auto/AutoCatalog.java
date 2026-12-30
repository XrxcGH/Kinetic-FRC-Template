package frc.robot.auto;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;

/**
 * The list of steps that exist ON THIS ROBOT, with the deployed code that is
 * running right now: every PathPlanner path, every Choreo trajectory, and every
 * registered {@link AutoAction}.
 *
 * <h2>Why the robot publishes this instead of a client hardcoding it</h2>
 * A client that lets somebody type a step name is a client that lets somebody
 * typo a step name, and a typo has to fail somewhere. The two places it can fail
 * are "the dashboard would not let me pick that" and "the robot sat still for
 * the whole autonomous of a match". Publishing the catalog puts the failure in the
 * first place. It also means the offered list is correct for the code actually
 * deployed on the robot in front of you: paths get renamed, actions get added,
 * and a hand-maintained second copy of the list is wrong the first week of
 * competition and stays wrong.
 *
 * <p>Everything here is read once, at construction, from the deploy directory.
 * Deployed files cannot change while the robot code is running, and a redeploy
 * restarts the code, so there is nothing to rescan.
 *
 * <h2>What is deliberately NOT here</h2>
 * The {@code .auto} files. A composed routine is built out of paths and actions,
 * which is one level below an auto; a step that ran a whole other auto would make
 * the ordering question ("what actually happens, in what order") unanswerable
 * from the routine text, which is the one thing the text has to answer. The
 * existing chooser still runs {@code .auto} files, unchanged.
 */
public final class AutoCatalog {

    /** Names of every deployed PathPlanner path, sorted, usable in a routine. */
    private final List<String> paths = new ArrayList<>();
    /** Names of every deployed Choreo trajectory, sorted, usable in a routine. */
    private final List<String> choreo = new ArrayList<>();
    /** Deployed files whose NAME cannot be written as a step. See {@link #scan}. */
    private final List<String> unusable = new ArrayList<>();
    // LinkedHashMap: registration order is declaration order in RobotContainer,
    // which is the order a person reads the robot code in, so it is also the least
    // surprising order for a generated list. Same reasoning as TuningManifest.
    private final Map<String, AutoAction> actions = new LinkedHashMap<>();

    /** Bumped whenever the catalog document changes, so a client can re-read it. */
    private int revision;

    AutoCatalog() {
        scan(new File(Filesystem.getDeployDirectory(), "pathplanner/paths"), ".path", paths);
        scan(new File(Filesystem.getDeployDirectory(), "choreo"), ".traj", choreo);
        revision = 1;
    }

    /**
     * Lists the deployed files of one kind, minus any whose name could never be
     * written as a step line.
     *
     * <p>A name containing the grammar's punctuation would be offered by the
     * catalog, picked by a person, and then reported by the robot as unknown,
     * which is the most confusing failure available. Naming it as unusable, with
     * the file name, at least points at the fix (rename the file in PathPlanner).
     */
    private void scan(File directory, String extension, List<String> into) {
        File[] files = directory.listFiles((dir, name) -> name.endsWith(extension));
        if (files == null) {
            // No such directory. Normal for a project with no Choreo trajectories,
            // and for pathplanner/paths it is already loud elsewhere: AutoBuilder
            // would have nothing to offer the chooser either.
            return;
        }
        Arrays.sort(files);
        for (File file : files) {
            String name = file.getName().substring(0, file.getName().length() - extension.length());
            if (AutoRoutine.isWritableName(name)) {
                into.add(name);
            } else {
                unusable.add(name + extension);
            }
        }
    }

    /**
     * Adds an action a routine may use. Call during robot construction, before the
     * first {@link AutoComposer#periodic(boolean)}, so the catalog a client reads
     * is complete on the first loop.
     *
     * <p>A duplicate name REPLACES the earlier one rather than throwing, matching
     * {@code TuningManifest.register}: it is normally a copy-paste bug, but it is
     * also what happens when a test builds a second RobotContainer in one JVM.
     */
    public void register(AutoAction action) {
        actions.put(action.name(), action);
        revision++;
    }

    /** True when a path with this exact name is deployed on this robot. */
    public boolean hasPath(String name) {
        return paths.contains(name);
    }

    /** True when a Choreo trajectory with this exact name is deployed on this robot. */
    public boolean hasChoreo(String name) {
        return choreo.contains(name);
    }

    /** The action with this exact name, or null. Names are case sensitive. */
    public AutoAction action(String name) {
        return actions.get(name);
    }

    /** Deployed path names, sorted. Never null. */
    public List<String> pathNames() {
        return List.copyOf(paths);
    }

    /** Deployed Choreo trajectory names, sorted. Never null. */
    public List<String> choreoNames() {
        return List.copyOf(choreo);
    }

    /** Registered action signatures, e.g. {@code Wait(seconds)}, in declaration order. */
    public List<String> actionSignatures() {
        List<String> out = new ArrayList<>(actions.size());
        for (AutoAction action : actions.values()) {
            out.add(action.signature());
        }
        return out;
    }

    /** Deployed files whose names cannot be written as a step. Usually empty. */
    public List<String> unusableFiles() {
        return List.copyOf(unusable);
    }

    /** Increments whenever the document below changes. */
    public int revision() {
        return revision;
    }

    /**
     * Loads a path by name, or null when it cannot be read.
     *
     * <p>Reading a path file parses JSON. It does not touch a motor, and it does
     * not schedule anything: {@link PathPlannerPath} is geometry, and only
     * {@code AutoBuilder.followPath} turns it into a command. That is what makes
     * it safe to do this from the validation pass while the robot is disabled.
     */
    PathPlannerPath load(AutoStep.Kind kind, String name) {
        try {
            return kind == AutoStep.Kind.CHOREO
                ? PathPlannerPath.fromChoreoTrajectory(name)
                : PathPlannerPath.fromPathFile(name);
        } catch (Exception ex) {
            DriverStation.reportError(
                "[Auto] Could not load " + kind.keyword() + " '" + name + "' for the composed "
                    + "routine: " + ex.getMessage(), false);
            return null;
        }
    }

    // ------------------------------------------------------------------
    // The published document. Hand-rolled JSON for the same reason
    // TunableSpec does it: adding a JSON dependency to a template that must
    // build offline on a school laptop is not worth the string building.
    // ------------------------------------------------------------------

    String toJson() {
        StringBuilder out = new StringBuilder(1024);
        out.append('{');
        jsonString(out, "protocol", AutoComposer.PROTOCOL_VERSION).append(',');
        out.append("\"revision\":").append(revision).append(',');
        jsonString(out, "root", AutoComposer.ROOT).append(',');
        jsonString(out, "stepsTopic", AutoComposer.STEPS_KEY).append(',');
        jsonString(out, "chooserOption", AutoComposer.OPTION_NAME).append(',');
        out.append("\"maxSteps\":").append(AutoRoutine.MAX_STEPS).append(',');
        out.append("\"maxCharacters\":").append(AutoRoutine.MAX_CHARACTERS).append(',');
        appendNames(out, "paths", paths).append(',');
        appendNames(out, "choreo", choreo).append(',');
        appendNames(out, "unusableFiles", unusable).append(',');
        out.append("\"actions\":[");
        boolean first = true;
        for (AutoAction action : actions.values()) {
            if (!first) {
                out.append(',');
            }
            first = false;
            action.appendJson(out);
        }
        return out.append("]}").toString();
    }

    private static StringBuilder appendNames(StringBuilder out, String field, List<String> names) {
        out.append('"').append(field).append("\":[");
        for (int i = 0; i < names.size(); i++) {
            if (i > 0) {
                out.append(',');
            }
            escape(out, names.get(i));
        }
        return out.append(']');
    }

    /** Appends {@code "name":"value"} with the value escaped. */
    static StringBuilder jsonString(StringBuilder out, String name, String value) {
        out.append('"').append(name).append("\":");
        return escape(out, value);
    }

    private static StringBuilder escape(StringBuilder out, String value) {
        out.append('"');
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            switch (c) {
                case '"': out.append("\\\""); break;
                case '\\': out.append("\\\\"); break;
                case '\n': out.append("\\n"); break;
                case '\r': out.append("\\r"); break;
                case '\t': out.append("\\t"); break;
                default:
                    if (c < 0x20) {
                        out.append(String.format("\\u%04x", (int) c));
                    } else {
                        out.append(c);
                    }
            }
        }
        return out.append('"');
    }
}
