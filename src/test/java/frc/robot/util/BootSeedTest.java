package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.time.Duration;
import java.util.function.DoubleSupplier;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;

/** When the robot may say "this mechanism is at its starting position". */
class BootSeedTest {
    @Test
    void onlyARealReadingNearZeroIsAFreshPowerUp() {
        assertTrue(BootSeed.isFreshPowerCycle("Test", 0.0, 0.0, 2.0, "deg"));
        assertFalse(BootSeed.isFreshPowerCycle("Test", 45.0, 0.0, 2.0, "deg"), "a redeploy with the arm raised");
        assertFalse(BootSeed.isFreshPowerCycle("Test", Double.NaN, 0.0, 2.0, "deg"), "the device sent nothing");
        assertTrue(BootSeed.gaveNoPosition("Test"), "so it must not move, even when it answers later");
        assertFalse(BootSeed.gaveNoPosition("Another"));
    }

    /** What a mechanism reads at the start of the code, after the code before it wrote this down. */
    private static boolean seeds(double start, double before, boolean lostBefore, double reading) {
        BootSeed.isFreshPowerCycle("Memory", 0.0, start, 2.0, "deg"); // the code before
        BootSeed.remember("memory", before, lostBefore);
        return BootSeed.isFreshPowerCycle("Memory", reading, start, 2.0, "deg");
    }

    @Test
    void aRedeployRemembersWhereItStood(@TempDir Path folder) throws Exception {
        DoubleSupplier realUptime = BootSeed.uptime;
        BootSeed.folder = folder;
        BootSeed.uptime = () -> 100.0;
        try {
            assertTrue(BootSeed.isFreshPowerCycle("Memory", 0.0, -60.0, 2.0, "deg"), "the power came on");
            assertFalse(seeds(-60.0, 0.5, false, 0.5), "it stood at 0 degrees, and that is no start angle");
            assertFalse(seeds(-60.0, 3.5, false, 1.5), "it sank a little while no code ran");
            assertFalse(seeds(-60.0, -60.0, false, -60.0), "it stood at its start");
            assertFalse(BootSeed.gaveNoPosition("Memory"), "all of these know where they are");
            assertTrue(seeds(0.0, 25.0, false, 0.0), "it was lowered to its start while no code ran");
            assertFalse(BootSeed.gaveNoPosition("Memory"));

            assertFalse(seeds(-60.0, 40.0, false, 0.0), "its controller restarted, or it fell there");
            assertTrue(BootSeed.gaveNoPosition("Memory"), "nobody knows, so it stays off");
        } finally {
            BootSeed.folder = null;
            BootSeed.uptime = realUptime;
        }
    }

    @Test
    void aLostZeroStaysLostUntilThePowerIsOff(@TempDir Path folder) throws Exception {
        DoubleSupplier realUptime = BootSeed.uptime;
        BootSeed.folder = folder;
        BootSeed.uptime = () -> 100.0;
        try {
            assertFalse(BootSeed.isFreshPowerCycle("Lost", 30.0, 0.0, 2.0, "deg"));
            BootSeed.remember("lost", Double.NaN, true);
            for (double reading : new double[] {0.0, 30.0}) {
                assertFalse(BootSeed.isFreshPowerCycle("Lost", reading, 0.0, 2.0, "deg"));
                assertTrue(BootSeed.gaveNoPosition("Lost"), "a new start of the code does not find it again");
            }
            BootSeed.uptime = () -> 20.0;
            assertTrue(BootSeed.isFreshPowerCycle("Lost", 0.0, 0.0, 2.0, "deg"), "the robot was off and on");
        } finally {
            BootSeed.folder = null;
            BootSeed.uptime = realUptime;
        }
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
