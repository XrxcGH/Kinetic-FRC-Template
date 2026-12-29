package frc.robot.auto;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.Constants;
import frc.robot.Constants.AutoConstants;
import frc.robot.subsystems.swerve.Swerve;

/**
 * Checks, before the match, that each path of a routine starts where the path
 * before it ends. PathPlanner does not check it: the path controller takes the gap
 * for an error and drives it, in a straight line, whatever is in the way.
 *
 * <p>Only the position counts. A PathPlanner path plans its turn from the way the
 * robot faces, within the path's own turning limit. Both alliances give the same
 * answer, because flipping moves both paths together.
 *
 * <p>Where the robot is cannot be known after an action that drives, or after a
 * path that something else may cut short (in a race, or beside the deadline of a
 * deadline group). The next path is then not checked. An action that drives, or
 * that sets the pose, must require the swerve, or it looks like one that does not.
 */
public final class PathJoins {

    private PathJoins() {}

    /** Why {@code to} cannot follow {@code from}, or "" when it can. */
    static String problem(PathPlannerPath from, PathPlannerPath to) {
        double meters = from.getPoint(from.numPoints() - 1).position.getDistance(to.getPoint(0).position);
        if (meters <= AutoConstants.MAX_START_ERROR_METERS) {
            return "";
        }
        return String.format(Locale.ROOT, "the end of '%s' is %.1f m from the start of '%s'. "
            + "Make the two paths join, or put a path between them.", from.name, meters, to.name);
    }

    /** Why the robot would skip this path, or "" when it takes time. */
    public static String noTime(PathPlannerPath path) { return noTime(path, Swerve.pathPlannerConfig()); }

    static String noTime(PathPlannerPath path, RobotConfig robot) {
        var plan = path.getIdealTrajectory(robot);
        if (plan.isEmpty() || plan.get().getTotalTimeSeconds() >= Constants.LOOP_PERIOD_SECS) {
            return "";
        }
        String noForce = noForce(robot.moduleConfig);
        return "PathPlanner plans 0 s for the path '" + path.name + "', so the robot would skip it. "
            + (noForce.isEmpty() ? "Make the path longer." : noForce);
    }

    /** Why PathPlanner plans no movement at all, or "". It takes a typed top speed below the free speed for friction. */
    public static String noForce(ModuleConfig module) {
        return module.torqueLoss < 0.999 * module.driveMotor.getTorque(module.driveCurrentLimit) ? ""
            : "SwerveConstants.MAX_LINEAR_SPEED_MPS is too low for SwerveConstants.DRIVE_CURRENT_LIMIT, so PathPlanner thinks "
                + "that the motors have no force left. Type AUTO for the speed, or raise the current limit. "
                + "OperatorConstants.DRIVE_SPEED_SCALE slows the driver down.";
    }

    /** True for a command that may leave the robot somewhere else. */
    static boolean drives(Command command) {
        return command.getRequirements().stream().anyMatch(Swerve.class::isInstance);
    }

    /**
     * The first two paths of a PathPlanner auto that do not join, in words, or "".
     *
     * <p>It reads the file itself, because PathPlanner's own list of an auto's paths
     * does not say what is between them, or which of them run in a race.
     *
     * @param autoJson the text of the {@code .auto} file
     */
    public static String problemInAuto(String autoJson) throws Exception {
        JsonNode auto = new ObjectMapper().readTree(autoJson);
        List<String> problems = new ArrayList<>();
        follow(auto.path("command"), auto.path("choreoAuto").asBoolean(), null, problems);
        return problems.isEmpty() ? "" : problems.get(0);
    }

    /**
     * Goes through one command of an auto, and the commands in it.
     *
     * @param last the path at whose end the robot stands before the command, or null when that is not known
     * @return the same for after the command
     */
    private static PathPlannerPath follow(JsonNode command, boolean choreo, PathPlannerPath last,
            List<String> problems) throws Exception {
        String type = command.path("type").asText();
        JsonNode data = command.path("data");
        JsonNode children = data.path("commands");
        switch (type) {
            case "path": {
                String name = data.path("pathName").asText();
                PathPlannerPath path = choreo
                    ? PathPlannerPath.fromChoreoTrajectory(name) : PathPlannerPath.fromPathFile(name);
                String problem = last == null ? "" : problem(last, path);
                if (!problem.isEmpty()) {
                    problems.add(problem);
                }
                return path;
            }
            case "sequential":
                for (JsonNode child : children) {
                    last = follow(child, choreo, last, problems);
                }
                return last;
            case "parallel":
            case "race":
            case "deadline": {
                PathPlannerPath after = last;
                for (int i = 0; i < children.size(); i++) {
                    PathPlannerPath end = follow(children.get(i), choreo, last, problems);
                    if (drives(children.get(i))) { // only one of them can: WPILib refuses two
                        boolean toItsEnd = children.size() == 1 || type.equals("parallel")
                            || (type.equals("deadline") && i == 0);
                        after = toItsEnd ? end : null;
                    }
                }
                return after;
            }
            default: // a wait, or a named command
                return drives(command) ? null : last;
        }
    }

    private static boolean drives(JsonNode command) {
        JsonNode data = command.path("data");
        String name = data.path("name").asText();
        boolean drives = command.path("type").asText().equals("path")
            || (NamedCommands.hasCommand(name) && drives(NamedCommands.getCommand(name)));
        for (JsonNode child : data.path("commands")) {
            drives |= drives(child);
        }
        return drives;
    }
}
