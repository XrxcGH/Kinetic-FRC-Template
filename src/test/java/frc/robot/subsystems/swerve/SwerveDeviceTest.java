package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.SwerveConstants;

/** The small decisions the swerve makes about real devices. */
class SwerveDeviceTest {

    /** The calibration measures "not inverted" as counterclockwise. Swapped, every wheel runs backward. */
    @Test
    void invertedMeansClockwise() {
        assertEquals(InvertedValue.CounterClockwise_Positive, ModuleIOTalonFX.inverted(false));
        assertEquals(InvertedValue.Clockwise_Positive, ModuleIOTalonFX.inverted(true));
    }

    /** A Pigeon 2 counts up counterclockwise, and the code must not flip that. */
    @Test
    void thePigeonCountsUpCounterclockwise() throws InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        GyroIO gyro = new GyroIOPigeon2();
        GyroIO.GyroIOInputs in = new GyroIO.GyroIOInputs();
        var sim = new Pigeon2(SwerveConstants.PIGEON_ID, SwerveConstants.CAN_BUS_HANDLE).getSimState();
        double giveUp = Timer.getFPGATimestamp() + 5.0;
        do { // the simulated CAN bus runs in real time
            sim.setRawYaw(30.0);
            Thread.sleep(20);
            gyro.updateInputs(in);
        } while (Math.abs(in.yawPosition.getDegrees()) < 1.0 && Timer.getFPGATimestamp() < giveUp);
        assertEquals(30.0, in.yawPosition.getDegrees(), 1.0);
    }

    /** A SPARK forgets the steering angle when it loses power, so it must be told again. */
    @Test
    void aNeoModuleIsToldItsAngleAgain() {
        assertTrue(ModuleIONeo.needsSeed(false, false, 1.0, 1.0, 0.0), "never told");
        assertFalse(ModuleIONeo.needsSeed(true, false, 1.0, 1.02, 0.0), "agrees");
        assertFalse(ModuleIONeo.needsSeed(true, false, 1.0, 1.0 + 2 * Math.PI, 0.0), "a full turn is the same angle");
        assertTrue(ModuleIONeo.needsSeed(true, false, 1.0, 0.0, 0.0), "restarted at 0");
        assertFalse(ModuleIONeo.needsSeed(true, false, 1.0, 0.0, 3.0), "wait until it stands still");
        assertTrue(ModuleIONeo.needsSeed(true, true, 1.0, 0.0, 3.0), "it said that it restarted: at once");
        assertFalse(ModuleIONeo.seedArrived(false, 0.0, 0.0), "0 is also what it says right after a restart");
        assertFalse(ModuleIONeo.seedArrived(true, 1.0, 0.0), "sent, but not there yet");
        assertTrue(ModuleIONeo.seedArrived(true, 1.0, 1.0 + 2 * Math.PI));
    }
}
