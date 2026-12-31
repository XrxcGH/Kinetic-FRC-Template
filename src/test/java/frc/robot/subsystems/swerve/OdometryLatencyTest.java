package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.hardware.TalonFX;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

/** A device that stops answering must not date the odometry samples back. */
class OdometryLatencyTest {

    private record Device(boolean answers, double latency) {}

    private static double average(Device... devices) {
        return PhoenixOdometryThread.averageLatency(devices, Device::answers, Device::latency);
    }

    @Test
    void aSilentDeviceDoesNotMoveTheSampleTime() {
        Device silent = new Device(false, 60.0);
        assertEquals(0.003, average(new Device(true, 0.002), silent, new Device(true, 0.004)), 1e-9);
        assertEquals(0.0, average(silent), "none answers");
    }

    @Test
    void aSignalAnswersOnlyAfterItsDeviceHasSentSomething() {
        assertTrue(HAL.initialize(500, 0));
        try (TalonFX motor = new TalonFX(50)) {
            var position = motor.getPosition(false);
            assertFalse(PhoenixOdometryThread.answers(position), "nothing has come yet: " + position.getStatus());
            for (int i = 0; i < 10 && !position.waitForUpdate(1.0).getStatus().isOK(); i++) { } // it answers in real time
            assertTrue(PhoenixOdometryThread.answers(position), position.getStatus().toString());
        }
    }
}
