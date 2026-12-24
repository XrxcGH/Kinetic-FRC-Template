package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

import frc.robot.hardware.LedBackend;

/** LEDS = NONE: a robot without a CANdle runs the same code, without lights. */
class NoLedsTest {
    @Test
    void aRobotWithoutLightsRuns() {
        assertTrue(HAL.initialize(500, 0));
        assertDoesNotThrow(() -> new LEDs(LedBackend.NONE, () -> false, () -> false).update());
    }
}
