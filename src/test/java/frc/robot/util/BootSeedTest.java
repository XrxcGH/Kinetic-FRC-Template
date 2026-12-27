package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.time.Duration;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;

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

    /**
     * As on a robot: AdvantageKit's Logger.start() puts its own clock behind Timer.getTimestamp(),
     * and that one stands still while the robot is being built. A SPARK that is not there must
     * not stop the robot code for good. (The logger itself refuses to start outside a robot.)
     */
    @Test
    void theWaitForASilentMotorEnds() {
        assertTrue(HAL.initialize(500, 0));
        RobotController.setTimeSource(() -> 1_000_000L);
        try {
            assertTimeoutPreemptively(Duration.ofSeconds(5), () -> assertFalse(BootSeed.answersWithin(0.2, () -> 0.0)));
            assertEquals(1.0, Timer.getTimestamp(), "this test needs the clock that stands still");
            assertTrue(BootSeed.answersWithin(0.2, () -> 12.0));
            double answersAt = Timer.getFPGATimestamp() + 0.1;
            assertTrue(BootSeed.answersWithin(2.0, () -> Timer.getFPGATimestamp() > answersAt ? 12.0 : 0.0));
        } finally {
            RobotController.setTimeSource(RobotController::getFPGATime);
        }
    }
}
