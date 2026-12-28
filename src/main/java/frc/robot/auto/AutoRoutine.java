package frc.robot.auto;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

/**
 * An ordered list of steps, parsed from text and CHECKED against what this robot
 * actually has, plus the plain-English report of everything wrong with it.
 *
 * <h2>The grammar</h2>
 * One step per line. Blank lines are ignored, and everything after a {@code #} is
 * a comment.
 *
 * <pre>
 *   # Two piece, left side. Composed in the pit, 2026-03-14.
 *   path: Example Path
 *   action: Aim
 *   action: Shoot
 *   action: Wait(0.5)
 * </pre>
 *
 * <p>A Choreo trajectory is {@code choreo: Demo}. Each path starts where the one
 * before it ends (see {@link PathJoins}).
 *
 * <p>It is text, one step per line, rather than JSON, because the person editing
 * it is standing in a pit with a laptop and a text box. A line they can read out
 * loud to a driver is worth more than a document a client has to render, and it
 * still parses in twenty lines. A client is free to generate it from a nicer
 * interface; the robot does not care which one wrote it.
 *
 * <h2>Validated while DISABLED, before anything runs</h2>
 * {@link #compile} resolves every name against {@link AutoCatalog} and loads
 * every path file. A misspelled step, a path that was deleted from the deploy
 * directory, a path that will not parse, two paths that do not join, an action
 * given the wrong number of numbers, or an empty routine are all reported on the
 * dashboard while the robot is still sitting still. An auto that fails silently at
 * second three of a match is the worst possible outcome, and it is the thing this
 * check exists to prevent.
 *
 * <p>Compiling schedules nothing. It builds each action once, only to ask whether
 * it drives, and throws it away. See {@link #toCommand()} for the one place the
 * routine's command is made, and {@code Robot.autonomousInit} for the one place it
 * is ever scheduled.
 */
public final class AutoRoutine {

    /**
     * Characters a step name may not contain, because the grammar above uses them
     * as punctuation. Checked at both ends: a deployed file or a registered action
     * whose name contains one is reported as unusable rather than being offered
     * and then mysteriously failing to parse.
     */
    public static final String RESERVED_CHARACTERS = "()#";

    /**
     * The most steps one routine may have.
     *
     * <p>Autonomous is twenty seconds long. Thirty-two steps is already more than
     * anybody can drive in that time, so this is not a limit a real routine meets;
     * it is a limit that keeps a pasted novel, a client bug, or a stuck key from
     * turning into a validation pass that loads a thousand path files every time
     * the text changes.
     */
    public static final int MAX_STEPS = 32;

    /** Matching cap on the raw text, for the same reason. Generous for 32 steps. */
    public static final int MAX_CHARACTERS = 4000;

    /** The routine a robot has when nobody has composed one. Never null anywhere. */
    public static final AutoRoutine EMPTY = new AutoRoutine("", null, List.of(), List.of(), List.of());

    private final String text;
    private final AutoCatalog catalog;
    private final List<AutoStep> steps;
    private final List<String> problems;
    private final List<String> warnings;
    private final String report;

    private AutoRoutine(String text, AutoCatalog catalog, List<AutoStep> steps,
            List<String> problems, List<String> warnings) {
        this.text = text;
        this.catalog = catalog;
        this.steps = Collections.unmodifiableList(steps);
        this.problems = Collections.unmodifiableList(problems);
        this.warnings = Collections.unmodifiableList(warnings);
        this.report = buildReport();
    }

    // ------------------------------------------------------------------
    // Parsing and validation
    // ------------------------------------------------------------------

    /** Parses the text and checks every step against what this robot has. */
    public static AutoRoutine compile(String text, AutoCatalog catalog) {
        String source = text == null ? "" : text;
        List<AutoStep> steps = new ArrayList<>();
        List<String> problems = new ArrayList<>();
        List<String> warnings = new ArrayList<>();

        if (source.length() > MAX_CHARACTERS) {
            problems.add("the routine text is " + source.length() + " characters, and the limit "
                + "is " + MAX_CHARACTERS + ". Nothing was read.");
            return new AutoRoutine(source, catalog, steps, problems, warnings);
        }

        // splitting on \n and trimming \r afterwards handles a client on Windows
        // writing CRLF, which is otherwise an invisible trailing character that
        // turns every name into one the catalog does not have.
        String[] lines = source.split("\n", -1);
        for (int i = 0; i < lines.length; i++) {
            parseLine(lines[i], i + 1, steps, problems);
            if (steps.size() > MAX_STEPS) {
                problems.add("more than " + MAX_STEPS + " steps. Nothing past line " + (i + 1)
                    + " was read.");
                break;
            }
        }

        if (problems.isEmpty()) {
            // Only resolve names once the text itself parsed. Reporting "no path
            // named ''" underneath a syntax error is noise on top of the real
            // problem, and the person only ever fixes the first one anyway.
            for (AutoStep step : steps) {
                validate(step, catalog, problems, warnings);
            }
        }
        if (problems.isEmpty()) {
            checkJoins(steps, catalog, problems);
        }
        return new AutoRoutine(source, catalog, steps, problems, warnings);
    }

    /** Each path must start where the path before it ends, unless an action between them drives. */
    private static void checkJoins(List<AutoStep> steps, AutoCatalog catalog, List<String> problems) {
        PathPlannerPath last = null;
        for (AutoStep step : steps) {
            boolean drives;
            try { // building it runs nothing, and finds here what would stop the routine at the start of the match
                drives = PathJoins.drives(step.path() == null ? catalog.action(step.name()).build(step.params())
                    : AutoBuilder.isConfigured() ? AutoBuilder.followPath(step.path()) : Commands.none());
            } catch (RuntimeException ex) {
                problems.add("line " + step.line() + ": '" + step.name() + "' cannot be built (" + ex.getMessage() + ")");
                last = null;
                continue;
            }
            if (step.path() == null) {
                last = drives ? null : last;
                continue;
            }
            for (String problem : new String[] {
                    last == null ? "" : PathJoins.problem(last, step.path()), PathJoins.noTime(step.path())}) {
                if (!problem.isEmpty()) {
                    problems.add("line " + step.line() + ": " + problem);
                }
            }
            last = step.path();
        }
    }

    private static void parseLine(String rawLine, int line, List<AutoStep> steps,
            List<String> problems) {
        String stripped = rawLine;
        int comment = stripped.indexOf('#');
        if (comment >= 0) {
            stripped = stripped.substring(0, comment);
        }
        stripped = stripped.trim();
        if (stripped.isEmpty()) {
            return;
        }

        int colon = stripped.indexOf(':');
        if (colon < 0) {
            problems.add("line " + line + ": every step must start with 'path:', 'choreo:' or "
                + "'action:'. This line is '" + stripped + "'.");
            return;
        }
        AutoStep.Kind kind = AutoStep.Kind.fromKeyword(stripped.substring(0, colon).trim());
        if (kind == null) {
            problems.add("line " + line + ": '" + stripped.substring(0, colon).trim()
                + "' is not a kind of step. Use 'path:', 'choreo:' or 'action:'.");
            return;
        }

        String rest = stripped.substring(colon + 1).trim();
        if (rest.isEmpty()) {
            problems.add("line " + line + ": '" + kind.keyword() + ":' names nothing.");
            return;
        }

        String name = rest;
        double[] params = new double[0];
        int open = rest.indexOf('(');
        if (rest.endsWith(")")) {
            if (open < 0) {
                problems.add("line " + line + ": there is a ')' with no '(' before it.");
                return;
            }
            name = rest.substring(0, open).trim();
            String inside = rest.substring(open + 1, rest.length() - 1).trim();
            if (!inside.isEmpty()) {
                String[] written = inside.split(",", -1);
                params = new double[written.length];
                for (int i = 0; i < written.length; i++) {
                    try {
                        params[i] = Double.parseDouble(written[i].trim());
                    } catch (NumberFormatException ex) {
                        problems.add("line " + line + ": '" + written[i].trim() + "' is not a "
                            + "number. Every value in the parentheses must be one.");
                        return;
                    }
                }
            }
        } else if (open >= 0) {
            problems.add("line " + line + ": there is a '(' with no ')' at the end of the line.");
            return;
        }

        if (name.isEmpty()) {
            problems.add("line " + line + ": the step has parameters but no name.");
            return;
        }
        steps.add(new AutoStep(kind, name, params, line));
    }

    private static void validate(AutoStep step, AutoCatalog catalog, List<String> problems,
            List<String> warnings) {
        String where = "line " + step.line() + ": ";
        if (step.kind() == AutoStep.Kind.ACTION) {
            AutoAction action = catalog.action(step.name());
            if (action == null) {
                problems.add(where + "'" + step.name() + "' is not an action this robot has. "
                    + "The list is at " + AutoComposer.ROOT + "/_Available/Actions.");
                return;
            }
            double[] written = step.params();
            if (written.length != action.params().size()) {
                problems.add(where + "'" + action.name() + "' takes " + action.params().size()
                    + " number(s), written as " + action.signature() + ", and this step gives "
                    + written.length + ".");
                return;
            }
            for (int i = 0; i < written.length; i++) {
                AutoAction.Param param = action.params().get(i);
                if (!Double.isFinite(written[i])) {
                    problems.add(where + param.name() + " is not a finite number.");
                } else if (param.wouldChange(written[i])) {
                    // A clamp is not a refusal. The robot will run the step with the
                    // value it is allowed to use, exactly as a tunable outside its
                    // range is clamped rather than rejected. It is said out loud
                    // here because a step quietly doing something other than what
                    // the text says is how a routine stops matching the plan.
                    warnings.add(where + param.name() + " is " + written[i] + ", which is outside "
                        + param.minimum() + " to " + param.maximum() + ". The robot will use "
                        + param.resolve(written[i]) + ".");
                }
            }
            return;
        }

        if (step.params().length > 0) {
            problems.add(where + "a " + step.kind().keyword() + " step takes no numbers in "
                + "parentheses. Follow it with an 'action:' step instead.");
            return;
        }
        boolean known = step.kind() == AutoStep.Kind.CHOREO
            ? catalog.hasChoreo(step.name()) : catalog.hasPath(step.name());
        if (!known) {
            problems.add(where + "no " + step.kind().keyword() + " named '" + step.name()
                + "' is deployed on this robot. The list is at " + AutoComposer.ROOT
                + "/_Available/" + (step.kind() == AutoStep.Kind.CHOREO ? "Choreo" : "Paths")
                + ". Names are case sensitive.");
            return;
        }
        step.resolvedPath = catalog.load(step.kind(), step.name());
        if (step.resolvedPath == null) {
            problems.add(where + "'" + step.name() + "' is deployed but could not be read. The "
                + "driver station log has the reason; the file is probably from a different "
                + "version of PathPlanner.");
        }
    }

    /** True when a name can be written as a step at all. See {@link #RESERVED_CHARACTERS}. */
    public static boolean isWritableName(String name) {
        if (name == null || name.isBlank() || !name.equals(name.trim())) {
            return false;
        }
        for (char c : RESERVED_CHARACTERS.toCharArray()) {
            if (name.indexOf(c) >= 0) {
                return false;
            }
        }
        return name.indexOf('\n') < 0 && name.indexOf('\r') < 0;
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /** The text this routine was compiled from, exactly as it was written. */
    public String text() {
        return text;
    }

    /** The steps, in order. Empty when the text was empty or would not parse. */
    public List<AutoStep> steps() {
        return steps;
    }

    /** Everything that stops this routine running, each naming its line. */
    public List<String> problems() {
        return problems;
    }

    /** Things the robot will do differently from what the text says, mostly clamps. */
    public List<String> warnings() {
        return warnings;
    }

    /** Nobody has composed anything. Not an error, just nothing to run. */
    public boolean isEmpty() {
        return steps.isEmpty() && problems.isEmpty();
    }

    /**
     * True when this routine is safe to run: it has at least one step and every
     * step names something this robot has.
     *
     * <p>An EMPTY routine is deliberately not valid. A routine with no steps that
     * "ran" would leave the robot sitting still for the whole autonomous with nothing
     * anywhere saying why, which is exactly the silent failure this design refuses.
     */
    public boolean isValid() {
        return !steps.isEmpty() && problems.isEmpty();
    }

    /** How many steps this routine has, valid or not. */
    public int stepCount() {
        return steps.size();
    }

    /**
     * The loaded paths, in step order, for the field preview and the start-pose
     * seed. Empty unless the routine is valid, because half a path list drawn on a
     * field is a picture of an auto that will not run.
     */
    public List<PathPlannerPath> paths() {
        if (!isValid()) {
            return List.of();
        }
        List<PathPlannerPath> out = new ArrayList<>();
        for (AutoStep step : steps) {
            if (step.path() != null) {
                out.add(step.path());
            }
        }
        return out;
    }

    /** The plain-English description of this routine and everything wrong with it. */
    public String report() {
        return report;
    }

    // ------------------------------------------------------------------
    // Building the command
    // ------------------------------------------------------------------

    /**
     * A FRESH command that runs these steps in order, or a command that does
     * nothing when the routine is not valid.
     *
     * <p>Fresh every call because WPILib forbids scheduling or re-composing one
     * Command instance twice, and {@code Robot.autonomousInit} calls this on EVERY
     * autonomous enable, which happens repeatedly in one power cycle during
     * practice. {@code AutoBuilder.followPath} returns a new command per call and
     * each {@link AutoAction} factory is required to do the same, so nothing here
     * is shared between two builds except the parsed path geometry, which is
     * immutable and which PathPlanner caches on purpose.
     *
     * <p>Path steps are alliance-flipped by PathPlanner itself, the same way a
     * {@code .auto} file's paths are. Nothing here flips anything.
     *
     * <p>The routine does NOT reset odometry, matching every {@code .auto} in this
     * project ({@code "resetOdom": false}). RobotContainer seeds the start pose
     * from the first path when vision has not localized the robot recently, and it
     * does that for a composed routine exactly as it does for an auto file.
     */
    public Command toCommand() {
        if (!isValid() || catalog == null) {
            return Commands.none().withName("Composed Routine (invalid)");
        }
        List<Command> commands = new ArrayList<>(steps.size());
        for (AutoStep step : steps) {
            if (step.path() != null) {
                commands.add(AutoBuilder.followPath(step.path()));
            } else {
                AutoAction action = catalog.action(step.name());
                if (action == null) {
                    // Unreachable: validation resolved every action name, and the
                    // catalog only grows during construction. Kept because "an auto
                    // that stops halfway through" is a worse answer than "one step
                    // did nothing", and a null here would do the former.
                    commands.add(Commands.none());
                } else {
                    commands.add(action.build(step.params()));
                }
            }
        }
        return Commands.sequence(commands.toArray(new Command[0])).withName("Composed Routine");
    }

    // ------------------------------------------------------------------
    // The report. This is the deliverable of the validation pass: it is what a
    // person reads on the dashboard while the robot is disabled, and it has to
    // be readable by somebody who does not write Java.
    // ------------------------------------------------------------------

    private String buildReport() {
        StringBuilder out = new StringBuilder(512);
        if (isEmpty()) {
            out.append("Composed routine: EMPTY. Nothing has been composed.\n");
            out.append("Write steps to ").append(AutoComposer.STEPS_KEY)
                .append(", one per line, for example:\n");
            out.append("    path: Example Path\n");
            out.append("    action: Aim\n");
            out.append("    action: Shoot\n");
            out.append("    action: Wait(0.5)\n");
            out.append("The steps this robot has are listed under ").append(AutoComposer.ROOT)
                .append("/_Available/. Until then the auto chooser behaves exactly as before.\n");
            return out.toString();
        }

        if (isValid()) {
            out.append("Composed routine: ").append(steps.size())
                .append(steps.size() == 1 ? " step. READY.\n" : " steps. READY.\n");
        } else {
            out.append("Composed routine: WILL NOT RUN. ").append(problems.size())
                .append(problems.size() == 1 ? " problem.\n" : " problems.\n");
        }

        for (AutoStep step : steps) {
            // The LINE number, not the step number, because that is what somebody
            // fixing this is looking at in a text box. Blank lines and comments do
            // not count as steps, so the two numbers disagree the moment anybody
            // writes a comment, and only one of them is useful.
            // "\n" rather than "%n": the report is read on a dashboard and copied
            // into a text file, and a report whose line endings depend on whether
            // the robot is a roboRIO or a laptop is one more thing to explain.
            out.append(String.format("  line %2d  %s\n", step.line(), step));
        }
        for (String problem : problems) {
            out.append("  PROBLEM  ").append(problem).append('\n');
        }
        for (String warning : warnings) {
            out.append("  WARNING  ").append(warning).append('\n');
        }

        if (!isValid()) {
            out.append("Autonomous will do NOTHING while this routine is selected. Fix the lines "
                + "above, or pick a different auto in the chooser.\n");
        }
        return out.toString();
    }
}
