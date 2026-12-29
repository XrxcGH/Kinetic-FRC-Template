package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.lang.reflect.Method;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.MatchResult;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

import frc.robot.hardware.Resolved.MechanismValues;

/**
 * A copied mechanism must not use anything of the original: its current limits, its CAN IDs,
 * its live values, or its name. A name that was forgotten in the copy still compiles, and a small
 * motor behind the current limit of a big one can burn. This finds most places that were forgotten. It reads
 * only HardwareSelection, Resolved, Backends, and the package of the copy. In a copy that lies in the package
 * of the original it finds less.
 */
class OwnNamesTest {

    private static final Path MAIN = Path.of("src", "main", "java", "frc", "robot");

    /** The packages that are no mechanisms. */
    private static final Set<String> OTHERS = Set.of("swerve", "vision", "leds");

    /**
     * What a mechanism shares with another one on purpose, as "package: Section", such as "hood: ShooterConstants".
     * Better give each mechanism a section of its own in Constants.
     */
    private static final Set<String> SHARED = Set.of();

    /** The code without its comments. */
    private static String code(Path file) throws IOException {
        return Files.readString(file).replaceAll("(?s)(\"(?:\\\\.|[^\"\\\\\\n])*\"|'(?:\\\\.|[^'\\\\])')|/\\*.*?\\*/|//[^\\n]*", "$1");
    }

    private static List<MatchResult> all(String regex, String text) {
        return Pattern.compile(regex).matcher(text).results().toList();
    }

    private static boolean starts(String name, String with) {
        return name.toLowerCase(Locale.ROOT).startsWith(with.toLowerCase(Locale.ROOT));
    }

    /** IntakePivot and IntakeRoller are both in the package intake. */
    @Test
    void noPackageNamesAnotherMechanism() throws IOException {
        List<Path> packages;
        try (Stream<Path> found = Files.list(MAIN.resolve("subsystems"))) {
            packages = found.filter(Files::isDirectory).filter(p -> !OTHERS.contains(p.getFileName().toString())).toList();
        }
        List<String> problems = new ArrayList<>();
        for (Path mine : packages) {
            List<Path> files;
            try (Stream<Path> found = Files.walk(mine)) {
                files = found.filter(f -> f.toString().endsWith(".java")).toList();
            }
            for (Path file : files) {
                // Resolved.Arm, ArmConstants.GEAR_RATIO, "ArmConstants.kP", "Arm", "Arm/kP", "Arm: ...", "[Arm] ...",
                // and tryUntilOk(5, "Arm motor "
                for (MatchResult m : all("\\bResolved\\.([A-Z]\\w*)\\.|\\b(\\w+)Constants\\.\\w+|\"\\[?(\\w+)(?:[/\\]:][^\"\\n]*)?\""
                        + "|tryUntilOk\\(\\s*\\w+,\\s*\"([^\"\\n]+)\"", code(file))) {
                    boolean section = m.group(2) != null;
                    String name = m.group(1) != null ? m.group(1) : section ? m.group(2)
                        : m.group(3) != null ? m.group(3) : m.group(4).replace(" ", ""); // "End effector motor"
                    for (Path other : packages) {
                        String theirs = other.getFileName().toString();
                        boolean uses = m.group(3) != null ? name.equalsIgnoreCase(theirs) : starts(name, theirs);
                        String my = mine.getFileName().toString();
                        if (!other.equals(mine) && uses && !starts(name, my)
                                && !(section && SHARED.contains(my + ": " + name + "Constants"))) {
                            problems.add(file.getFileName() + ": " + m.group());
                        }
                    }
                }
            }
        }
        assertTrue(problems.isEmpty(), "These places use something of another mechanism. Change each one to the name of the "
            + "mechanism that it is in, and give each mechanism a section of its own in Constants. (To share a section on "
            + "purpose, add it to SHARED in OwnNamesTest.)\n" + String.join("\n", problems));
    }

    /** No two mechanisms in HardwareSelection take a value from the same constant. The section can have any name. */
    @Test
    void eachMechanismTypesItsOwnConstants() throws IOException {
        String[] blocks = code(MAIN.resolve("hardware").resolve("HardwareSelection.java")).split("new MechanismInputs\\(\"");
        Map<String, String> usedBy = new HashMap<>();
        for (int i = 1; i < blocks.length; i++) {
            String block = blocks[i].split(";", 2)[0];
            String name = block.substring(0, block.indexOf('"'));
            for (MatchResult m : all("\\b\\w+Constants\\.\\w+", block)) {
                String other = usedBy.put(m.group(), name);
                assertTrue(other == null || other.equals(name), "HardwareSelection: \"" + name + "\" and \"" + other
                    + "\" both use " + m.group() + ". Give each mechanism constants of its own");
            }
        }
        assertTrue(usedBy.size() >= Resolved.shipped().mechanisms().size(), "the scanner is broken");

        Set<String> used = new HashSet<>();
        for (MechanismValues m : Resolved.shipped().mechanisms()) {
            m.values().values().forEach(v -> {
                assertTrue(used.add(v.key()), "HardwareSelection has the key " + v.key() + " twice");
                assertTrue(used.add(v.field()), "HardwareSelection names the constant " + v.field() + " twice");
            });
        }
        assertEquals(Resolved.shipped().selection().mechanisms().size(), Resolved.shipped().mechanisms().size(),
            "HardwareSelection has two mechanisms with one name");
    }

    /** What the subsystems and the IO classes read, for each mechanism, is what was resolved for its name. */
    @Test
    void eachMechanismReadsItsOwnValues() throws ReflectiveOperationException {
        for (MechanismValues m : Resolved.shipped().mechanisms()) {
            Class<?> mine = Class.forName(Resolved.class.getName() + "$" + m.name());
            assertEquals(m.motor(), mine.getMethod("motor").invoke(null), m.name());
            assertEquals(m.supplyCurrentLimit().value(), mine.getMethod("supplyCurrentLimit").invoke(null), m.name());
            assertEquals(m.statorCurrentLimit().value(), mine.getMethod("statorCurrentLimit").invoke(null), m.name());
        }
        for (Class<?> c : Resolved.class.getDeclaredClasses()) {
            for (Method method : c.getDeclaredMethods()) {
                if (method.getName().equals("statorCurrentLimit") && !c.isRecord()) {
                    Resolved.shipped().mechanism(c.getSimpleName()); // it throws when HardwareSelection does not have it
                }
            }
        }
    }

    /** Which of the two IO classes is built follows the motor of the same mechanism. */
    @Test
    void eachBackendAsksForItsOwnMotor() throws IOException {
        String backends = code(MAIN.resolve("hardware").resolve("Backends.java"));
        List<MatchResult> methods = all("public static (\\w+)IO \\w+\\(Mode mode\\) \\{\\s*switch \\(mechanism\\(mode, \"(\\w+)\"\\)\\)",
            backends);
        assertEquals(all("\\bmechanism\\(mode, \"", backends).size(), methods.size(), "the scanner is broken");
        for (MatchResult m : methods) {
            assertTrue(starts(m.group(2), m.group(1)), "Backends: " + m.group());
        }
    }
}
