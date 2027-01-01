package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** What the drive team can see: the alerts, on every tab, and that no match log is saved. */
class DriveTeamScreenTest {

    @Test
    void everyTabShowsTheAlerts() throws Exception {
        JsonNode layout = new ObjectMapper().readTree(Path.of("src/main/deploy/elastic-layout.json").toFile());
        assertTrue(layout.path("tabs").size() > 0, "the layout has no tabs");
        for (JsonNode tab : layout.path("tabs")) {
            boolean alerts = false;
            for (JsonNode widget : tab.path("grid_layout").path("containers")) {
                alerts |= widget.path("properties").path("topic").asText().equals("/SmartDashboard/Alerts");
            }
            assertTrue(alerts, "the tab " + tab.path("name").asText()
                + " needs a widget with the topic /SmartDashboard/Alerts");
        }
    }

    /** A file stands for a stick that is there and takes nothing, such as a write-protected one. */
    @Test
    void aStickThatTakesNoFileCountsAsNone(@TempDir Path folder) throws Exception {
        assertFalse(Robot.canSaveLog(Files.createFile(folder.resolve("locked")).toFile()));
        Path stick = Files.createDirectory(folder.resolve("stick"));
        assertTrue(Robot.canSaveLog(stick.toFile()));
        assertEquals(0, stick.toFile().list().length, "the trial file is removed");
    }

    private static List<String> logWarnings() {
        SmartDashboard.updateValues();
        return Stream.of(NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Alerts/warnings")
            .getStringArray(new String[0])).filter(text -> text.contains("No match log is being saved")).toList();
    }

    /** Missing, taking no file, almost full, and one that does not answer. */
    @Test
    void withoutAGoodUsbStickItSaysThatNothingIsSaved(@TempDir Path folder) throws Exception {
        assertTrue(HAL.initialize(500, 0));
        File full = new File(folder.toString()) {
            @Override public long getUsableSpace() { return 10L * 1024 * 1024; }
        };
        File stuck = new File(folder.toString()) {
            @Override
            public long getUsableSpace() {
                try {
                    Thread.sleep(20_000);
                } catch (InterruptedException ex) {
                    Thread.currentThread().interrupt();
                }
                return Long.MAX_VALUE;
            }
        };
        File locked = Files.createFile(folder.resolve("locked")).toFile();
        for (File stick : new File[] {new File("no-such-stick"), locked, full, stuck}) {
            int before = logWarnings().size();
            long start = System.nanoTime();
            Robot.startMatchLog(stick);
            assertTrue(System.nanoTime() - start < 15e9, "the robot code waits for the stick");
            List<String> warnings = logWarnings();
            assertEquals(before + 1, warnings.size(), stick + ": " + warnings);
            assertTrue(warnings.get(0).contains("FAT32 USB stick with at least 50 MB"), warnings.get(0));
        }
    }
}
