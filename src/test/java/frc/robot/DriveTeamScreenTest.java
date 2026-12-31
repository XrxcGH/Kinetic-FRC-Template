package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.file.Path;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** What the drive team can see: the alerts, on every tab, and that no match log is saved. */
class DriveTeamScreenTest {

    @Test
    void everyTabShowsTheAlerts() throws Exception {
        JsonNode layout = new ObjectMapper().readTree(Path.of("src/main/deploy/elastic-layout.json").toFile());
        assertEquals(4, layout.path("tabs").size());
        for (JsonNode tab : layout.path("tabs")) {
            boolean alerts = false;
            for (JsonNode widget : tab.path("grid_layout").path("containers")) {
                alerts |= widget.path("properties").path("topic").asText().equals("/SmartDashboard/Alerts");
            }
            assertTrue(alerts, tab.path("name").asText());
        }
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
