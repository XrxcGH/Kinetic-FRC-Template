package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;

import frc.robot.Constants;
import frc.robot.hardware.PathPlannerSettingsWriter.Result;

/**
 * The settings.json writer: it changes only the derived keys,
 * keeps the GUI's own keys and their order, and leaves {@code driveMotorType}
 * alone for a motor the GUI has no name for.
 */
class PathPlannerSettingsWriterTest {

    private static final String GUI_FILE = """
        {
          "robotWidth": 0.9,
          "robotLength": 0.9,
          "holonomicMode": true,
          "pathFolders": ["Swerve Tests"],
          "defaultMaxVel": 3.0,
          "robotMass": 50.0,
          "robotMOI": 6.883,
          "robotTrackwidth": 0.5,
          "driveWheelRadius": 0.048,
          "driveGearing": 6.75,
          "maxDriveSpeed": 4.5,
          "driveMotorType": "krakenX60",
          "driveCurrentLimit": 60.0,
          "wheelCOF": 1.2,
          "flModuleX": 0.25,
          "flModuleY": 0.25,
          "frModuleX": 0.25,
          "frModuleY": -0.25,
          "blModuleX": -0.25,
          "blModuleY": 0.25,
          "brModuleX": -0.25,
          "brModuleY": -0.25,
          "bumperOffsetX": 0.0,
          "robotFeatures": []
        }
        """;

    private static HardwareSelection.Builder base() {
        HardwareSelection.Builder b = ReferenceRobot.selection().toBuilder();
        b.vendorLibraries = EnumSet.allOf(VendorLibrary.class);
        return b;
    }

    private static List<String> keys(String json) {
        List<String> out = new ArrayList<>();
        Matcher m = Pattern.compile("\"([A-Za-z]+)\"\\s*:").matcher(json);
        while (m.find()) {
            out.add(m.group(1));
        }
        return out;
    }

    private static String raw(String json, String key) {
        Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*([^,\\n]+)").matcher(json);
        assertTrue(m.find(), key);
        return m.group(1).trim();
    }

    @Test
    void writesTheDerivedKeysAndNothingElse() {
        Resolved r = ReferenceRobot.resolved();
        Result result = PathPlannerSettingsWriter.rewrite(GUI_FILE, PathPlannerSettingsWriter.fields(r, 1.1), "KRAKEN_X60");
        String out = result.json();

        assertEquals(keys(GUI_FILE), keys(out), "the key order is the GUI's");
        // The GUI's own keys are byte for byte what they were.
        for (String key : List.of("holonomicMode", "pathFolders", "defaultMaxVel", "bumperOffsetX", "robotFeatures")) {
            assertEquals(raw(GUI_FILE, key), raw(out, key), key);
        }
        assertEquals("5.95813518729", raw(out, "maxDriveSpeed")); // WPILib 2026's Kraken X60 curve
        assertEquals("5.35714285714", raw(out, "driveGearing"));
        assertEquals("0.0508", raw(out, "driveWheelRadius"));
        assertEquals("90.0", raw(out, "driveCurrentLimit"));
        assertEquals("1.1", raw(out, "wheelCOF"));
        assertEquals("0.85", raw(out, "robotWidth"));
        assertEquals("68.0", raw(out, "robotMass"));
        assertEquals("0.314325", raw(out, "flModuleX"));
        assertEquals("-0.314325", raw(out, "brModuleY"));
        assertEquals("\"krakenX60\"", raw(out, "driveMotorType"), "already right, so untouched");
        assertTrue(result.warnings().isEmpty(), result.warnings().toString());

        // A second run changes nothing, so the build leaves the file alone.
        Result again = PathPlannerSettingsWriter.rewrite(out, PathPlannerSettingsWriter.fields(r, 1.1), "KRAKEN_X60");
        assertEquals(out, again.json());
        assertTrue(again.changed().isEmpty(), again.changed().toString());
    }

    @Test
    void aMotorSwapRewritesTheMotorAndItsLimit() {
        HardwareSelection.Builder b = base();
        b.driveMotor = Motor.NEO;
        Resolved neo = Resolved.of(b.build());
        String out = PathPlannerSettingsWriter.rewrite(GUI_FILE, PathPlannerSettingsWriter.fields(neo, 1.1), "NEO")
            .json();
        assertEquals("\"NEO\"", raw(out, "driveMotorType"));
        assertEquals("60.0", raw(out, "driveCurrentLimit"));
        assertEquals(PathPlannerSettingsWriter.format(neo.swerve().theoreticalMaxSpeedMps()), raw(out, "maxDriveSpeed"));

        HardwareSelection.Builder pro = base();
        pro.phoenixPro = true;
        String foc = PathPlannerSettingsWriter.rewrite(GUI_FILE,
            PathPlannerSettingsWriter.fields(Resolved.of(pro.build()), 1.1), "KRAKEN_X60").json();
        assertEquals("\"krakenX60FOC\"", raw(foc, "driveMotorType"));
    }

    @Test
    void aMotorWithNoGuiNameKeepsTheOldOneAndSaysSo() {
        HardwareSelection.Builder b = base();
        b.driveMotor = Motor.NEO_2;
        Resolved r = Resolved.of(b.build());
        Map<String, Object> fields = PathPlannerSettingsWriter.fields(r, 1.1);
        assertEquals(null, fields.get("driveMotorType"));
        Result result = PathPlannerSettingsWriter.rewrite(GUI_FILE, fields, "NEO_2");
        assertEquals("\"krakenX60\"", raw(result.json(), "driveMotorType"));
        assertEquals(List.of("NEO_2 has no driveMotorType in the PathPlanner GUI; settings.json keeps its old "
            + "motor. The robot uses the in-code RobotConfig, so only the GUI preview is affected."),
            result.warnings());
        // The rest is still written.
        assertEquals(PathPlannerSettingsWriter.format(r.swerve().driveCurrentLimit().value()),
            raw(result.json(), "driveCurrentLimit"));
    }

    @Test
    void anUnresolvedValueIsNotWritten() {
        HardwareSelection.Builder b = base();
        b.moduleRatio = ModuleRatio.CUSTOM; // DRIVE_GEAR_RATIO AUTO: nothing to derive from
        Result result = PathPlannerSettingsWriter.rewrite(GUI_FILE,
            PathPlannerSettingsWriter.fields(Resolved.of(b.build()), 1.1), "KRAKEN_X60");
        assertEquals("6.75", raw(result.json(), "driveGearing"));
        assertEquals("4.5", raw(result.json(), "maxDriveSpeed"));
        assertTrue(result.warnings().stream().anyMatch(w -> w.startsWith("driveGearing is not resolved")),
            result.warnings().toString());
    }

    @Test
    void numbersAreWrittenTheWayTheGuiWritesThem() {
        assertEquals("68.0", PathPlannerSettingsWriter.format(68.0));
        assertEquals("0.314325", PathPlannerSettingsWriter.format(0.31432499999999997));
        assertEquals("-0.314325", PathPlannerSettingsWriter.format(-0.31432499999999997));
        assertEquals("8.18833333333", PathPlannerSettingsWriter.format(8.188333333333333));
    }

    @Test
    void aMissingKeyIsReportedNotAdded() {
        String noCof = GUI_FILE.replace("  \"wheelCOF\": 1.2,\n", "");
        Result result = PathPlannerSettingsWriter.rewrite(noCof, PathPlannerSettingsWriter.shippedFields(), "KRAKEN_X60");
        assertTrue(!result.json().contains("wheelCOF"));
        assertTrue(result.warnings().stream().anyMatch(w -> w.contains("\"wheelCOF\"")), result.warnings().toString());
    }

    /** The committed file is what the writer would write, so the build has nothing to change. */
    @Test
    void theCommittedFileIsUpToDate() throws Exception {
        String json = Files.readString(Path.of("src", "main", "deploy", "pathplanner", "settings.json"));
        Motor drive = Constants.Hardware.DRIVE_MOTOR;
        Result result = PathPlannerSettingsWriter.rewrite(json, PathPlannerSettingsWriter.shippedFields(), drive.name());
        assertTrue(result.changed().isEmpty(), "settings.json is stale: " + result.changed());
        List<String> warnings = new ArrayList<>(result.warnings());
        // The PathPlanner GUI has no name for some motors. The writer says so, and that is all right.
        if (drive.pathPlannerName(Derived.usesFoc(Constants.Hardware.PHOENIX_PRO, drive)) == null) {
            warnings.removeIf(w -> w.startsWith(drive.name() + " has no driveMotorType"));
        }
        assertTrue(warnings.isEmpty(), warnings.toString());
    }
}
