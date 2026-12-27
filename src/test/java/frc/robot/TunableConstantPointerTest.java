package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

/**
 * Every live tunable's {@code constant} pointer (frc-tuning/1.1's paste target:
 * where a tuning snapshot tells a person to type the number) names a field
 * that exists in {@link Constants}. An AUTO field keeps its name, so pasting a
 * number over AUTO is the override; a pointer to a field that was renamed or
 * removed would send that paste nowhere.
 *
 * <p>The pointers are read from the source, the same way
 * {@link TuningKeySnapshotTest} reads the keys. A pointer built at runtime (the
 * preset helpers' {@code "ArmConstants.Preset." + preset.name()}) is not a
 * literal and is not checked here.
 */
class TunableConstantPointerTest {

    private static final Pattern CONSTANT = Pattern.compile("\\.constant\\(\\s*\"([^\"]*)\"\\s*\\)");

    /** An example in a comment is no tunable. A "//" inside a text, such as a web address, stays. */
    static String withoutComments(String source) {
        return source.replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("(?m)^\\s*//.*$", "");
    }

    static List<String> pointersIn(String source) {
        List<String> out = new ArrayList<>();
        Matcher m = CONSTANT.matcher(withoutComments(source));
        while (m.find()) {
            out.add(m.group(1));
        }
        return out;
    }

    /** True when "XConstants.FIELD" names a static field of a class nested in Constants. */
    static boolean exists(String pointer) {
        int dot = pointer.indexOf('.');
        if (dot <= 0 || pointer.indexOf('.', dot + 1) >= 0) {
            return false;
        }
        String cls = pointer.substring(0, dot);
        String name = pointer.substring(dot + 1);
        for (Class<?> nested : Constants.class.getDeclaredClasses()) {
            if (nested.getSimpleName().equals(cls)) {
                try {
                    Field f = nested.getDeclaredField(name);
                    return Modifier.isStatic(f.getModifiers());
                } catch (NoSuchFieldException e) {
                    return false;
                }
            }
        }
        return false;
    }

    @Test
    void theScannerFindsPointers() {
        String src = ".constant(\"ArmConstants.kV\")\n.constant(\n    \"SwerveConstants.DRIVE_kS\")\n";
        assertEquals(List.of("ArmConstants.kV", "SwerveConstants.DRIVE_kS"), pointersIn(src));
        assertEquals(List.of(), pointersIn("/** .constant(\"A.b\") */"));
        assertTrue(exists("ArmConstants.kV"));
        assertTrue(!exists("ArmConstants.NOT_A_FIELD"));
        assertTrue(!exists("NotAClass.kV"));
    }

    @Test
    void everyConstantPointerNamesARealField() throws Exception {
        List<String> problems = new ArrayList<>();
        int count = 0;
        Path root = Path.of("src", "main", "java");
        try (Stream<Path> files = Files.walk(root)) {
            for (Path f : (Iterable<Path>) files::iterator) {
                if (!f.toString().endsWith(".java")) {
                    continue;
                }
                for (String pointer : pointersIn(Files.readString(f))) {
                    count++;
                    // An empty pointer means "no Constants field" and is allowed.
                    if (!pointer.isEmpty() && !exists(pointer)) {
                        problems.add(root.relativize(f) + ": .constant(\"" + pointer + "\")");
                    }
                }
            }
        }
        assertTrue(problems.isEmpty(), "These tunables point at a Constants field that does not exist:\n"
            + String.join("\n", problems));
        assertTrue(count > 100, "found only " + count + " constant pointers; the scanner is broken");
    }
}
