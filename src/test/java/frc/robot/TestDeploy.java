package frc.robot;

import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;

import edu.wpi.first.wpilibj.Filesystem;

/**
 * A temporary copy of the deploy folder, with paths of the tests' own. So the tests keep passing
 * when a team deletes or changes the paths and autos that this template comes with.
 */
public final class TestDeploy {
    private TestDeploy() {}

    /** From (2, 4) to (5, 4), at up to 3 m/s. The auto with the same name drives only this path. */
    public static final String STRAIGHT = "Fixture Straight";
    /** From (5, 4) back to (2, 4). */
    public static final String BACK = "Fixture Back";
    /** From (2, 4) to (2, 6). */
    public static final String STRAFE = "Fixture Strafe";
    /** A Choreo trajectory with one split, in src/test/resources. */
    public static final String CHOREO = "Fixture";

    private static String realProject;
    private static Path deploy;

    /** Call it before anything reads the deploy folder. */
    public static void open(Path project) throws IOException {
        Path real = Filesystem.getDeployDirectory().toPath();
        deploy = project.resolve("src/main/deploy");
        try (var files = Files.walk(real)) {
            for (Path file : files.toList()) {
                Path to = deploy.resolve(real.relativize(file).toString());
                Files.createDirectories(Files.isDirectory(file) ? to : to.getParent());
                if (!Files.isDirectory(file)) {
                    Files.copy(file, to);
                }
            }
        }
        for (String folder : new String[] {"pathplanner/paths", "pathplanner/autos", "choreo"}) {
            Files.createDirectories(deploy.resolve(folder));
        }
        realProject = System.setProperty("user.dir", project.toString());
        if (!Filesystem.getDeployDirectory().toPath().equals(deploy)) {
            throw new IOException("the tests cannot use their own deploy folder");
        }
        path(STRAIGHT, 2.0, 4.0, 5.0, 4.0, 1.0, "");
        path(BACK, 5.0, 4.0, 2.0, 4.0, 1.0, "");
        path(STRAFE, 2.0, 4.0, 2.0, 6.0, 0.7, "");
        auto(STRAIGHT, "sequential", follow(STRAIGHT));
        try (InputStream choreo = TestDeploy.class.getResourceAsStream("/" + CHOREO + ".traj")) {
            Files.copy(choreo, deploy.resolve("choreo/" + CHOREO + ".traj"));
        }
    }

    public static void close() { System.setProperty("user.dir", realProject); }

    private static Path file(String name) { return deploy.resolve("pathplanner/" + name); }

    public static void change(String name, String from, String to) throws IOException {
        String text = Files.readString(file(name));
        if (!text.contains(from)) {
            throw new IOException(name + " has no " + from);
        }
        Files.writeString(file(name), text.replace(from, to));
    }

    /** A straight path. The robot faces away from the blue wall. */
    public static void path(String name, double fromX, double fromY, double toX, double toY, double handle, String marker)
            throws IOException {
        double length = Math.hypot(toX - fromX, toY - fromY);
        double x = (toX - fromX) / length * handle;
        double y = (toY - fromY) / length * handle;
        Files.writeString(file("paths/" + name + ".path"), "{\"version\": \"2025.0\", \"waypoints\": ["
            + "{\"anchor\": " + point(fromX, fromY) + ", \"prevControl\": null, \"nextControl\": "
            + point(fromX + x, fromY + y) + ", \"isLocked\": false, \"linkedName\": null}, "
            + "{\"anchor\": " + point(toX, toY) + ", \"prevControl\": " + point(toX - x, toY - y)
            + ", \"nextControl\": null, \"isLocked\": false, \"linkedName\": null}], "
            + "\"rotationTargets\": [], \"constraintZones\": [], \"pointTowardsZones\": [], \"eventMarkers\": [" + marker
            + "], \"globalConstraints\": {\"maxVelocity\": 3.0, \"maxAcceleration\": 4.0, \"maxAngularVelocity\": 540.0, "
            + "\"maxAngularAcceleration\": 720.0, \"nominalVoltage\": 12.0, \"unlimited\": false}, "
            + "\"goalEndState\": {\"velocity\": 0, \"rotation\": 0.0}, "
            + "\"reversed\": false, \"folder\": null, \"idealStartingState\": {\"velocity\": 0, \"rotation\": 0.0}, "
            + "\"useDefaultConstraints\": true}");
    }

    private static String point(double x, double y) { return "{\"x\": " + x + ", \"y\": " + y + "}"; }

    static void auto(String name, String group, String... commands) throws IOException {
        Files.writeString(file("autos/" + name + ".auto"), "{\"version\": \"2025.0\", \"command\": {\"type\": \"" + group
            + "\", \"data\": {\"commands\": [" + String.join(",", commands) + "]}}, \"resetOdom\": false, \"folder\": null, "
            + "\"choreoAuto\": false}");
    }

    /** An auto whose path steps are splits of Choreo trajectories. */
    static void choreoAuto(String name, String... commands) throws IOException {
        auto(name, "sequential", commands);
        change("autos/" + name + ".auto", "\"choreoAuto\": false", "\"choreoAuto\": true");
    }

    static String follow(String path) { return "{\"type\": \"path\", \"data\": {\"pathName\": \"" + path + "\"}}"; }

    static String named(String command) { return "{\"type\": \"named\", \"data\": {\"name\": \"" + command + "\"}}"; }
}
