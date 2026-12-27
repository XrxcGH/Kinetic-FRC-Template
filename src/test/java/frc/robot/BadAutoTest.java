package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import com.pathplanner.lib.auto.NamedCommands;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;

import frc.robot.RobotHarness.Mode;

/**
 * An auto with a mistake is named while the robot is disabled, and then the robot stands still.
 * The bad files are only in a temporary copy of the deploy folder.
 */
class BadAutoTest {
    private static final String STRAIGHT = "Test - Straight 3m"; // ends at (5, 4)
    private static final String MISSING_SPLIT = "Bad Split";

    @TempDir static Path project;
    private static String realProject;
    private static RobotHarness h;

    @BeforeAll
    static void build() throws Exception {
        Path real = Filesystem.getDeployDirectory().toPath();
        Path copy = project.resolve("src/main/deploy");
        try (var files = Files.walk(real)) {
            for (Path file : files.toList()) {
                Path to = copy.resolve(real.relativize(file).toString());
                Files.createDirectories(Files.isDirectory(file) ? to : to.getParent());
                if (!Files.isDirectory(file)) {
                    Files.copy(file, to);
                }
            }
        }
        realProject = System.setProperty("user.dir", project.toString());
        assertEquals(copy, Filesystem.getDeployDirectory().toPath());

        path("From 4.1", 4.1, 2.0, 1.0, "");
        path("From 3.9", 3.9, 2.0, 1.0, "");
        path("Short", 3.0, 3.2, 0.1, "");
        path("Marker", 2.0, 5.0, 1.0, "{\"name\": \"m\", \"waypointRelativePos\": 0.5, \"endWaypointRelativePos\": null, "
            + "\"command\": " + named("Drives") + "}");
        auto("Gap 0.9", "sequential", follow(STRAIGHT) + "," + follow("From 4.1"));
        auto("Gap 1.1", "sequential", follow(STRAIGHT) + "," + follow("From 3.9"));
        auto("No Time", "sequential", follow("Short"));
        auto("With Marker", "sequential", follow("Marker"));
        auto("Beside", "parallel", follow(STRAIGHT) + "," + named("Drives"));
        auto("Old File", "sequential", follow(STRAIGHT));
        change("autos/Old File.auto", "2025.0", "2023.0");
        auto(MISSING_SPLIT, "sequential", follow("Demo.5")); // Demo.traj has only split 0
        change("autos/" + MISSING_SPLIT + ".auto", "\"choreoAuto\": false", "\"choreoAuto\": true");

        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        // The dashboard has kept this choice since before the code started.
        NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Auto Mode/selected").setString(MISSING_SPLIT);
        h = new RobotHarness();
        SmartDashboard.updateValues();
        h.robot.autoChooser.periodic(); // AdvantageKit's logger calls this on a robot
        assertEquals(MISSING_SPLIT, h.robot.autoChooser.get());
        h.run(0.1);
        assertTrue(h.robot.getAutoStartProblem().contains(MISSING_SPLIT));
        NamedCommands.registerCommand("Drives", Commands.runOnce(() -> { }, h.robot.swerve));
    }

    @AfterAll
    static void close() {
        h.close();
        System.setProperty("user.dir", realProject);
    }

    private static Path file(String name) { return project.resolve("src/main/deploy/pathplanner/" + name); }

    private static void change(String name, String from, String to) throws IOException {
        String text = Files.readString(file(name));
        assertTrue(text.contains(from), name + " has no " + from);
        Files.writeString(file(name), text.replace(from, to));
    }

    /** A straight path along y = 4. */
    private static void path(String name, double from, double to, double handle, String marker) throws IOException {
        double way = Math.signum(to - from) * handle;
        String constraints = "{\"maxVelocity\": 3.0, \"maxAcceleration\": 4.0, \"maxAngularVelocity\": 540.0, "
            + "\"maxAngularAcceleration\": 720.0, \"nominalVoltage\": 12.0, \"unlimited\": false}";
        Files.writeString(file("paths/" + name + ".path"), "{\"version\": \"2025.0\", \"waypoints\": ["
            + "{\"anchor\": {\"x\": " + from + ", \"y\": 4.0}, \"prevControl\": null, \"nextControl\": {\"x\": "
            + (from + way) + ", \"y\": 4.0}, \"isLocked\": false, \"linkedName\": null}, "
            + "{\"anchor\": {\"x\": " + to + ", \"y\": 4.0}, \"prevControl\": {\"x\": " + (to - way)
            + ", \"y\": 4.0}, \"nextControl\": null, \"isLocked\": false, \"linkedName\": null}], "
            + "\"rotationTargets\": [], \"constraintZones\": [], \"pointTowardsZones\": [], \"eventMarkers\": [" + marker
            + "], \"globalConstraints\": " + constraints + ", \"goalEndState\": {\"velocity\": 0, \"rotation\": 0.0}, "
            + "\"reversed\": false, \"folder\": null, \"idealStartingState\": {\"velocity\": 0, \"rotation\": 0.0}, "
            + "\"useDefaultConstraints\": true}");
    }

    private static void auto(String name, String group, String commands) throws IOException {
        Files.writeString(file("autos/" + name + ".auto"), "{\"version\": \"2025.0\", \"command\": {\"type\": \"" + group
            + "\", \"data\": {\"commands\": [" + commands + "]}}, \"resetOdom\": false, \"folder\": null, "
            + "\"choreoAuto\": false}");
    }

    private static String follow(String path) {
        return "{\"type\": \"path\", \"data\": {\"pathName\": \"" + path + "\"}}";
    }

    private static String named(String command) {
        return "{\"type\": \"named\", \"data\": {\"name\": \"" + command + "\"}}";
    }

    /** Selects the auto, enables it, and returns the highest speed, m/s. */
    private static double drive(String auto, String... because) {
        h.reset(new Pose2d());
        h.select(auto);
        h.run(0.1);
        String problem = h.robot.getAutoStartProblem();
        assertEquals(because.length == 0, problem.isEmpty(), auto + ": " + problem);
        for (String text : because) {
            assertTrue(problem.contains(text), auto + ": " + problem);
        }
        h.setMode(Mode.AUTO);
        double fastest = 0.0;
        for (int i = 0; i < 100; i++) {
            h.run(Constants.LOOP_PERIOD_SECS);
            fastest = Math.max(fastest, h.speed());
        }
        return fastest;
    }

    private static void refused(String auto, String... because) {
        assertTrue(drive(auto, because) < 0.05, auto + " drives");
    }

    @Test
    void aGapIsRefusedFromOneMeterOn() {
        assertTrue(drive("Gap 0.9") > 1.0);
        refused("Gap 1.1", "Gap 1.1", "the end of '" + STRAIGHT + "' is 1.1 m from the start of 'From 3.9'");
    }

    @Test
    void aChoreoSplitThatIsGoneDoesNotStopTheRobotCode() {
        refused(MISSING_SPLIT, MISSING_SPLIT, "a Choreo split that it uses is not in the .traj file");
        h.setMode(Mode.TELEOP);
        h.run(0.5);
    }

    @Test
    void anAutoThatCannotBeBuiltIsNamedBeforeTheMatch() {
        refused("With Marker", "cannot be built", "requires the swerve");
        refused("Beside", "cannot be built", "requires the swerve");
        refused("Old File", "PathPlanner cannot build 'Old File'");
        h.setMode(Mode.DISABLED);
        h.type("path: Marker");
        assertTrue(h.robot.autoComposer.report().contains("line 1: 'Marker' cannot be built"), h.robot.autoComposer.report());
    }

    @Test
    void aPathThatTakesNoTimeIsNamed() { refused("No Time", "plans 0 s for the path 'Short'"); }
}