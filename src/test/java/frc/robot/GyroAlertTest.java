package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import frc.robot.hardware.Gyro;

/**
 * {@code GYRO = NONE} is a supported choice (the swerve takes its heading from
 * the wheels), so it must not raise the "gyro disconnected" alert or hold
 * Driver/Ready false. A fitted gyro that stops answering still does both.
 */
class GyroAlertTest {

    @Test
    void noGyroFittedIsNotAFault() {
        assertFalse(Dashboard.gyroMissing(Gyro.NONE, false));
    }

    @Test
    void aFittedGyroThatDoesNotAnswerIsAFault() {
        assertTrue(Dashboard.gyroMissing(Gyro.PIGEON2, false));
        assertFalse(Dashboard.gyroMissing(Gyro.PIGEON2, true));
    }
}
