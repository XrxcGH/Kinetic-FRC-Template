package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;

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

    @Test
    void withoutAUsbStickItSaysThatNothingIsSaved() {
        assertTrue(HAL.initialize(500, 0));
        Robot.startMatchLog(new File("no-such-stick"));
        SmartDashboard.updateValues();
        String warnings = String.join("\n", NetworkTableInstance.getDefault()
            .getEntry("/SmartDashboard/Alerts/warnings").getStringArray(new String[0]));
        assertTrue(warnings.contains("No match log is being saved"), warnings);
        assertTrue(warnings.contains("FAT32 USB stick"), warnings);
    }
}
