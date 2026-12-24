package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** When the robot may say "this mechanism is at its starting position". */
class BootSeedTest {
    @Test
    void onlyARealReadingNearZeroIsAFreshPowerUp() {
        assertTrue(BootSeed.isFreshPowerCycle("Test", 0.0, 2.0, "deg"));
        assertFalse(BootSeed.isFreshPowerCycle("Test", 45.0, 2.0, "deg"), "a redeploy with the arm raised");
        assertFalse(BootSeed.isFreshPowerCycle("Test", Double.NaN, 2.0, "deg"), "the device sent nothing");
        assertTrue(BootSeed.gaveNoPosition("Test"), "so it must not move, even when it answers later");
        assertFalse(BootSeed.gaveNoPosition("Another"));
    }
}
