package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

import frc.robot.hardware.LedBackend;

/** LEDS = NONE: a robot without a CANdle runs the same code, without lights. */
class NoLedsTest {
    @Test
    void aRobotWithoutLightsRuns() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        LEDs leds = new LEDs(LedBackend.NONE, () -> false, () -> false);
        assertDoesNotThrow(leds::update);
        var candle = LEDs.class.getDeclaredField("candle");
        candle.setAccessible(true);
        assertNull(candle.get(leds), "a CANdle that is not there would only fill the console with errors");
    }
}
