package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.lang.reflect.Method;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.regex.MatchResult;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

import frc.robot.hardware.Resolved.MechanismValues;

/**
 * A copied mechanism must not use anything of the original: its current limits, its CAN IDs,
 * its live values, or its name. A name that was forgotten in the copy still compiles, and a small
 * motor behind the current limit of a big one can burn. This names every place that was forgotten.
 */
class OwnNamesTest {

    private static final Path MAIN = Path.of("src", "main", "java", "frc", "robot");

    /** The packages that are no mechanisms. */
    private static final Set<String> OTHERS = Set.of("swerve", "vision", "leds");

    private static String code(Path file) throws IOException {
        return Files.readString(file).replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("(?m)^\\s*//.*$", "");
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
            try (Stream<Path> found = Files.list(mine)) {
                files = found.filter(f -> f.toString().endsWith(".java")).toList();
            }
            for (Path file : files) {
                // Resolved.Arm, ArmConstants.MOTOR_ID, "Arm", "Arm/kP", and "[Arm] ..."
                for (MatchResult m : all("\\bResolved\\.([A-Z]\\w*)\\.|\\b(\\w+)Constants\\.\\w*ID\\b|\"\\[?(\\w+)(?:[/\\]][^\"\\n]*)?\"",
                        code(file))) {
                    String name = m.group(1) != null ? m.group(1) : m.group(2) != null ? m.group(2) : m.group(3);
                    for (Path other : packages) {
                        String theirs = other.getFileName().toString();
                        boolean uses = m.group(3) != null ? name.equalsIgnoreCase(theirs) : starts(name, theirs);
                        if (!other.equals(mine) && uses && !starts(name, mine.getFileName().toString())) {
                            problems.add(file.getFileName() + ": " + m.group());
                        }
                    }
                }
            }
        }
        assertTrue(packages.size() > 1, "the scanner is broken");
        assertTrue(problems.isEmpty(), "These places use something of another mechanism:\n" + String.join("\n", problems));
    }

    /** Each mechanism in HardwareSelection takes every value from one Constants section, its own. */
    @Test
    void eachMechanismTypesItsOwnConstants() throws IOException {
        String[] blocks = code(MAIN.resolve("hardware").resolve("HardwareSelection.java")).split("new MechanismInputs\\(\"");
        int found = 0;
        for (int i = 1; i < blocks.length; i++) {
            String block = blocks[i].split(";", 2)[0];
            String name = block.substring(0, block.indexOf('"'));
            for (MatchResult m : all("\\b(\\w+)Constants\\b|fields\\(\"(\\w+)\"", block)) {
                String theirs = m.group(1) != null ? m.group(1) : m.group(2);
                assertTrue(starts(name, theirs), "HardwareSelection: the mechanism \"" + name + "\" uses " + m.group());
                found++;
            }
        }
        assertTrue(found > 2 * Resolved.shipped().mechanisms().size(), "the scanner is broken");

        Set<String> used = new HashSet<>();
        for (MechanismValues m : Resolved.shipped().mechanisms()) {
            m.values().values().forEach(v -> assertTrue(used.add(v.key()), "HardwareSelection has the key " + v.key() + " twice"));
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
        List<MatchResult> methods = all("public static (\\w+)IO \\w+\\(Mode mode\\) \\{\\s*switch \\(mechanism\\(mode, \"(\\w+)\"\\)\\)",
            code(MAIN.resolve("hardware").resolve("Backends.java")));
        assertTrue(methods.size() > 1, "the scanner is broken");
        for (MatchResult m : methods) {
            assertTrue(starts(m.group(2), m.group(1)), "Backends: " + m.group());
        }
    }
}
