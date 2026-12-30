package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import java.util.Set;

import org.junit.jupiter.api.Test;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import frc.robot.util.TuningManifest;

/**
 * The state machine asks for its preset positions on every loop, so a new number
 * would move an enabled mechanism at once. Every preset must therefore wait for
 * the next disable. {@code LiveTuningContractTest} checks that waiting works.
 */
class PresetsWaitForDisableTest {

    private static final Set<String> PRESETS = Set.of(
        "Elevator/StowedHeight", "Elevator/LowHeight", "Elevator/MidHeight", "Elevator/HighHeight",
        "Arm/StowedAngle", "Arm/IntakeAngle", "Arm/ScoreAngle",
        "Wrist/StowedAngle", "Wrist/IntakeAngle", "Wrist/ScoreAngle",
        "Intake/RetractedAngle", "Intake/DeployedAngle",
        "Climber/RetractedPosition", "Climber/ExtendedPosition", "Climber/ClimbedPosition");

    @Test
    void everyPresetPositionWaits() throws Exception {
        RobotHarness h = new RobotHarness();
        try {
            int found = 0;
            for (JsonNode entry : new ObjectMapper().readTree(TuningManifest.toJson()).get("entries")) {
                String key = entry.get("key").asText();
                // Also a preset that is not in the list yet, for example of a copied mechanism. Travel limits are not presets.
                if (key.matches(".*(Height|Angle|Position)") && !key.matches(".*(Min|Max)[A-Za-z]*")) {
                    assertFalse(entry.get("safeWhileEnabled").asBoolean(), "a preset position needs unsafeWhileEnabled: " + entry);
                }
                if (PRESETS.contains(key)) {
                    found++;
                    assertFalse(entry.get("safeWhileEnabled").asBoolean(), entry.toString());
                }
            }
            assertEquals(PRESETS.size(), found, "PRESETS must name the presets that this robot has, and no others");
        } finally {
            h.close();
        }
    }
}
