package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

import frc.robot.Constants;
import frc.robot.hardware.Resolved.Source;
import frc.robot.hardware.Resolved.Value;

/**
 * The override rule (backends design 2.6, with U6): a typed value wins and
 * says so, AUTO resolves to the derived value and says so, a typed ratio more
 * than 5% from the catalog's is reported with both numbers, a kV never
 * derives and carries its datasheet seed as information only, and nothing
 * outside frc.robot.hardware reads an AUTO field directly.
 */
class OverrideRuleTest {

    @Test
    void aFiniteTypedValueWins() {
        Value v = Resolved.resolveRatio("Swerve/DriveGearRatio", "SwerveConstants.DRIVE_GEAR_RATIO", 5.5,
            5.357, "SDS_MK4I L3_PLUS", "");
        assertEquals(5.5, v.value());
        assertEquals(Source.TYPED, v.source());
        assertEquals("5.5 typed", v.describe());
        assertFalse(v.disagrees(), "3% off is not reported");
    }

    @Test
    void autoResolvesToTheDerivedValue() {
        Value v = Resolved.resolveRatio("Swerve/DriveGearRatio", "SwerveConstants.DRIVE_GEAR_RATIO", Double.NaN,
            5.357, "SDS_MK4I L3_PLUS", "");
        assertEquals(5.357, v.value());
        assertEquals(Source.DERIVED, v.source());
        assertEquals("5.357 derived (SDS_MK4I L3_PLUS)", v.describe());
    }

    @Test
    void neitherTypedNorDerivableIsMissingAndNamesTheField() {
        Value v = Resolved.resolve("Swerve/DriveGearRatio", "SwerveConstants.DRIVE_GEAR_RATIO", Double.NaN,
            Double.NaN, "CUSTOM", "");
        assertEquals(Source.MISSING, v.source());
        assertTrue(Double.isNaN(v.value()));
        assertEquals("missing: type SwerveConstants.DRIVE_GEAR_RATIO", v.describe());
    }

    @Test
    void aTypedRatioFarFromTheDerivedOneIsReportedWithBoth() {
        Value v = Resolved.resolveRatio("Swerve/DriveGearRatio", "SwerveConstants.DRIVE_GEAR_RATIO", 6.0, 5.357,
            "SDS_MK4I L3_PLUS", "");
        assertEquals(6.0, v.value(), "the typed value still wins");
        assertTrue(v.disagrees());
        assertEquals("6 typed; derived 5.357 (SDS_MK4I L3_PLUS) differs by more than 5%", v.describe());

        assertFalse(Resolved.resolveRatio("k", "f", 1.04, 1.0, "b", "").disagrees(), "4% is inside the band");
        assertTrue(Resolved.resolveRatio("k", "f", 1.06, 1.0, "b", "").disagrees(), "6% is outside it");
        assertFalse(Resolved.resolve("k", "f", 2.0, 1.0, "b", "").disagrees(), "only a ratio has a threshold");
    }

    @Test
    void aKvNeverDerivesAndItsSeedIsInformationOnly() {
        Value typed = Resolved.typedOnly("Arm/kV", "ArmConstants.kV", 0.0, 7.2, "Kraken X60, G 60", "V");
        assertEquals(0.0, typed.value(), "the typed value wins");
        assertFalse(typed.disagrees(), "a kV is never held to a threshold");
        assertTrue(typed.hasSeed());
        assertEquals("0 V typed; datasheet seed 7.2 V (Kraken X60, G 60), information only", typed.describe());

        Value auto = Resolved.typedOnly("Arm/kV", "ArmConstants.kV", Double.NaN, 7.2, "Kraken X60, G 60", "V");
        assertEquals(Source.MISSING, auto.source(), "AUTO does not fall back to the seed");
        assertTrue(Double.isNaN(auto.value()));
        assertEquals("missing: type ArmConstants.kV", auto.describe());
    }

    @Test
    void theRobotRecordsEverySource() {
        Resolved r = ReferenceRobot.resolved();
        Map<String, String> meta = r.metadata();
        assertEquals("KRAKEN_X60", meta.get("Hardware/DriveMotor"));
        assertTrue(meta.get("Hardware/SteerMotor").startsWith("KRAKEN_X60 (AUTO"), meta.get("Hardware/SteerMotor"));
        assertTrue(meta.get("Hardware/Swerve/DriveKv").startsWith("0.102 V per wheel rad/s typed"),
            meta.get("Hardware/Swerve/DriveKv"));
        assertTrue(meta.get("Hardware/Swerve/DriveKv").contains("datasheet seed 0.1023"),
            meta.get("Hardware/Swerve/DriveKv"));
        // The arm ships kV = 0; the seed is logged beside it, as information only.
        assertTrue(meta.get("Hardware/Arm/kV").startsWith("0 V per mechanism rot/s typed; datasheet seed 7.2 "),
            meta.get("Hardware/Arm/kV"));
        for (Value v : r.values()) {
            assertTrue(meta.containsKey("Hardware/" + v.key()), "no metadata for " + v.key());
        }
        assertFalse(r.report().isEmpty());
        Resolved live = Resolved.shipped();
        assertEquals(live.swerve().driveKv().value(), Resolved.Swerve.driveKv());
        assertEquals(live.mechanism("Arm").kV().value(), Resolved.Arm.kV());
    }

    // ------------------------------------------------------------------
    // Nothing outside frc.robot.hardware reads an AUTO field.
    // ------------------------------------------------------------------

    /** Constants fields currently left AUTO (NaN), as "XConstants.FIELD". */
    private static List<String> autoFields() throws Exception {
        List<String> out = new ArrayList<>();
        for (Class<?> nested : Constants.class.getDeclaredClasses()) {
            for (Field f : nested.getDeclaredFields()) {
                if (Modifier.isStatic(f.getModifiers()) && f.getType() == double.class) {
                    f.setAccessible(true);
                    if (Double.isNaN(f.getDouble(null))) {
                        out.add(nested.getSimpleName() + "." + f.getName());
                    }
                }
            }
        }
        return out;
    }

    /** Lines in {@code source} that read one of {@code fields}. */
    static List<String> readersIn(String source, List<String> fields) {
        List<String> hits = new ArrayList<>();
        String[] lines = source.split("\n", -1);
        for (String field : fields) {
            Pattern p = Pattern.compile("\\b" + Pattern.quote(field) + "\\b");
            for (int i = 0; i < lines.length; i++) {
                // Drop string literals (a tunable's .constant("ArmConstants.kV") names
                // the field without reading it), then line comments.
                String code = lines[i].replaceAll("\"(?:[^\"\\\\]|\\\\.)*\"", "\"\"").replaceAll("//.*$", "");
                if (p.matcher(code).find() && !code.trim().startsWith("*")) {
                    hits.add((i + 1) + ": " + lines[i].trim());
                }
            }
        }
        return hits;
    }

    @Test
    void theScannerFindsAReaderAndIgnoresCommentsAndStrings() {
        String src = "double a = ArmConstants.kV;\n"
            + "// ArmConstants.kV in a comment\n"
            + " * {@link ArmConstants#kV} in javadoc\n"
            + "double b = ArmConstants.kVOther;\n"
            + ".constant(\"ArmConstants.kV\")\n";
        List<String> hits = readersIn(src, List.of("ArmConstants.kV"));
        assertEquals(List.of("1: double a = ArmConstants.kV;"), hits);
    }

    @Test
    void noCodeOutsideTheHardwarePackageReadsAnAutoField() throws Exception {
        List<String> fields = autoFields();
        List<String> problems = new ArrayList<>();
        Path root = Path.of("src", "main", "java");
        Path hardware = root.resolve(Path.of("frc", "robot", "hardware"));
        Path constants = root.resolve(Path.of("frc", "robot", "Constants.java"));
        try (Stream<Path> files = Files.walk(root)) {
            for (Path f : (Iterable<Path>) files::iterator) {
                if (!f.toString().endsWith(".java") || f.startsWith(hardware) || f.equals(constants)) {
                    continue;
                }
                for (String hit : readersIn(Files.readString(f), fields)) {
                    problems.add(root.relativize(f) + ":" + hit);
                }
            }
        }
        assertTrue(problems.isEmpty(), "These read an AUTO field directly; read frc.robot.hardware.Resolved "
            + "instead (an AUTO field is NaN):\n" + String.join("\n", problems));
    }
}
