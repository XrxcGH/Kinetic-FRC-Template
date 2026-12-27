package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.SwerveCalibration;
import frc.robot.hardware.SwerveCalibration.Corner;

/** The small decisions the swerve makes about real devices. */
class SwerveDeviceTest {

    /** The calibration measures "not inverted" as counterclockwise. Swapped, every wheel runs backward. */
    @Test
    void invertedMeansClockwise() {
        assertEquals(InvertedValue.CounterClockwise_Positive, ModuleIOTalonFX.inverted(false));
        assertEquals(InvertedValue.Clockwise_Positive, ModuleIOTalonFX.inverted(true));
    }

    /**
     * A Pigeon 2 counts up counterclockwise, and the code must not flip that. The heading of
     * the whole swerve is checked, because that is what steers the robot.
     */
    @Test
    void turningCounterclockwiseRaisesTheHeading() throws InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        Swerve swerve = new Swerve(new GyroIOPigeon2(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        var sim = new Pigeon2(SwerveConstants.PIGEON_ID, SwerveConstants.CAN_BUS_HANDLE).getSimState();
        double giveUp = Timer.getFPGATimestamp() + 5.0;
        do { // the simulated CAN bus runs in real time
            sim.setRawYaw(30.0);
            Thread.sleep(20);
            swerve.periodic();
        } while (Math.abs(swerve.getRotation().getDegrees()) < 1.0 && Timer.getFPGATimestamp() < giveUp);
        assertEquals(30.0, swerve.getRotation().getDegrees(), 1.0);
    }

    /**
     * The simulated devices take every setting, so the refusal is put in by hand. The module has
     * to pass it on, because Swerve refuses to drive only when it hears of it.
     */
    @Test
    void aRealModuleThatRefusedItsSettingsSaysSo() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        var config = new SwerveConstants.ModuleConfig(41, 42, 43);
        var measured = SwerveCalibration.boot().module(Corner.FRONT_LEFT);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true); // while disabled it would try again
        DriverStationSim.notifyNewData();
        for (ModuleIO module : new ModuleIO[] {
                new ModuleIOTalonFX(config, measured), new ModuleIONeo(config, measured)}) {
            ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
            var problem = module.getClass().getDeclaredField(module instanceof ModuleIONeo ? "settingsProblem" : "problem");
            problem.setAccessible(true);
            assertEquals("", problem.get(module), "the simulated devices took everything");
            problem.set(module, "drive motor 41 did not take its settings");
            module.updateInputs(in);
            assertEquals("drive motor 41 did not take its settings", in.problem, module.getClass().getSimpleName());
        }
    }

    /** A SPARK forgets the steering angle when it loses power, so it must be told again. */
    @Test
    void aNeoModuleIsToldItsAngleAgain() {
        assertTrue(ModuleIONeo.needsSeed(false, 1.0, 1.0, 0.0), "never told");
        assertFalse(ModuleIONeo.needsSeed(true, 1.0, 1.02, 0.0), "agrees");
        assertFalse(ModuleIONeo.needsSeed(true, 1.0, 1.0 + 2 * Math.PI, 0.0), "a full turn is the same angle");
        assertTrue(ModuleIONeo.needsSeed(true, 1.0, 0.0, 0.0), "restarted at 0");
        assertFalse(ModuleIONeo.needsSeed(true, 1.0, 0.0, 3.0), "wait until it stands still");
    }
}
