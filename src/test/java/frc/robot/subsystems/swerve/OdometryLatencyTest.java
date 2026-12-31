package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

/** A device that stops answering must not date the odometry samples back. */
class OdometryLatencyTest {

    @Test
    void aSilentDeviceDoesNotMoveTheSampleTime() throws InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        try (TalonFX answers = new TalonFX(50); TalonFX silent = new TalonFX(51)) {
            var good = answers.getPosition();
            var dead = silent.getPosition();
            BaseStatusSignal.setUpdateFrequencyForAll(100, good, dead);
            // The simulated controllers answer in real time, and not always at the first try.
            assertTrue(BaseStatusSignal.waitForAll(5.0, good, dead).isOK(), "both answer at first");
            dead.setUpdateFrequency(0); // as good as unplugged
            Thread.sleep(1500);
            BaseStatusSignal.refreshAll(good, dead);
            assertTrue(dead.getTimestamp().getLatency() > 1.0, "its latency grows: " + dead.getTimestamp().getLatency());
            double latency = PhoenixOdometryThread.averageLatency(new BaseStatusSignal[] {good, dead});
            assertTrue(latency < 0.1, "latency " + latency);
            assertEquals(0.0, PhoenixOdometryThread.averageLatency(new BaseStatusSignal[] {dead}), "none answers");
        }
    }
}
