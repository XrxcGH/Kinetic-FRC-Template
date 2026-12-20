package frc.robot.auto;

import com.pathplanner.lib.path.PathPlannerPath;

/**
 * ONE step of a composed routine: either a named path to drive, or a named robot
 * action to perform, with the parameters that action takes.
 *
 * <p>A step is inert data. It holds a name and some numbers; it holds no
 * {@link edu.wpi.first.wpilibj2.command.Command}, it schedules nothing, and
 * building one cannot move the robot. The step becomes a command only inside
 * {@link AutoRoutine#toCommand()}, and that command only runs when
 * {@code Robot.autonomousInit} hands it to the scheduler.
 *
 * <p>The line number is carried all the way through so a validation problem can
 * name the line somebody typed rather than the index of a step they never
 * counted. "line 3" is actionable at 11pm in a pit; "step 2 of 4" is not,
 * because blank lines and comments do not count as steps.
 */
public final class AutoStep {

    /** What kind of thing this step is. Decides which catalog list its name is looked up in. */
    public enum Kind {
        /** A PathPlanner {@code .path} file from {@code deploy/pathplanner/paths}. */
        PATH("path"),
        /** A Choreo {@code .traj} trajectory from {@code deploy/choreo}. */
        CHOREO("choreo"),
        /** A robot action registered with {@link AutoCatalog#register(AutoAction)}. */
        ACTION("action");

        private final String keyword;

        Kind(String keyword) {
            this.keyword = keyword;
        }

        /** The word that starts a step line, e.g. {@code path:}. Always lower case. */
        public String keyword() {
            return keyword;
        }

        /** The kind for a keyword, case-insensitively, or null when it is not one of ours. */
        static Kind fromKeyword(String word) {
            for (Kind kind : values()) {
                if (kind.keyword.equalsIgnoreCase(word)) {
                    return kind;
                }
            }
            return null;
        }
    }

    private final Kind kind;
    private final String name;
    private final double[] params;
    private final int line;

    /**
     * The loaded path, for a PATH or CHOREO step, filled in by
     * {@link AutoRoutine}'s validation pass.
     *
     * <p>Resolved once, while the robot is disabled, rather than when the routine
     * is built on an autonomous enable. A path file that is missing or corrupt is
     * then a problem printed on the dashboard before the match, which is the whole
     * point of validating early: an auto that fails at second three of a match is
     * the outcome this feature exists to prevent.
     */
    PathPlannerPath resolvedPath;

    AutoStep(Kind kind, String name, double[] params, int line) {
        this.kind = kind;
        this.name = name;
        this.params = params;
        this.line = line;
    }

    public Kind kind() {
        return kind;
    }

    /** The path name or action name, exactly as it was written. */
    public String name() {
        return name;
    }

    /** The parameters as written, before any clamp. Empty for a path step. */
    public double[] params() {
        return params.clone();
    }

    /** 1-based line number in the routine text this step came from. */
    public int line() {
        return line;
    }

    /** The loaded path, or null for an action step or an unresolved one. */
    public PathPlannerPath path() {
        return resolvedPath;
    }

    /** The canonical text of this step, which is what the report prints back. */
    @Override
    public String toString() {
        StringBuilder out = new StringBuilder(kind.keyword()).append(": ").append(name);
        if (params.length > 0) {
            out.append('(');
            for (int i = 0; i < params.length; i++) {
                if (i > 0) {
                    out.append(", ");
                }
                out.append(trim(params[i]));
            }
            out.append(')');
        }
        return out.toString();
    }

    /** 1.5 rather than 1.5000000000000002, and 2 rather than 2.0, for a report a person reads. */
    private static String trim(double value) {
        if (value == Math.rint(value) && Double.isFinite(value) && Math.abs(value) < 1e15) {
            return Long.toString((long) value);
        }
        return Double.toString(value);
    }
}
