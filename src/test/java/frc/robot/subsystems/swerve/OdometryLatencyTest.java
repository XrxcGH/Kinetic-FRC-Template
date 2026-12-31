package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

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
}
