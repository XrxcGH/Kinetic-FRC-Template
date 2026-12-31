package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.util.TuningManifest;
import frc.robot.util.TuningSwitch;

/** Two typing mistakes in live tuning must not send every preset to the same height. */
class TravelLimitsTest {

    private final double[] softLimits = new double[2];
    private final Elevator[] elevator = new Elevator[1];

    private void loop() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
        elevator[0].periodic();
    }

    private static void type(String key, double value) {
        NetworkTableInstance.getDefault().getEntry(TuningManifest.ROOT + "/" + key).setDouble(value);
    }

    @AfterEach
    void close() {
        Logger.end();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
    }

    @Test
    void crossedLimitsAreRefused() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(false);
        Logger.AdvancedHooks.disableRobotBaseCheck();
        Logger.start();
        assumeTrue(Constants.LoggingConstants.TUNING_AVAILABLE, "your team has removed live tuning");
        TuningSwitch.initialize();
        elevator[0] = new Elevator(new ElevatorIO() {
            @Override
            public void setSoftLimits(double minInches, double maxInches) {
                softLimits[0] = minInches;
                softLimits[1] = maxInches;
            }
        });
        loop();
        NetworkTableInstance.getDefault().getEntry(TuningSwitch.CONTROL_KEY).setBoolean(true);
        loop();
        loop();

        type("Elevator/MaxPosition", 30.0);
        loop();
        loop();
        assertEquals(30.0, softLimits[1], 1e-9, "a good number is used");

        type("Elevator/MaxPosition", 5.0);
        type("Elevator/MinPosition", 15.0);
        loop();
        loop();
        assertEquals(Constants.ElevatorConstants.MIN_POSITION, softLimits[0], 1e-9);
        assertEquals(30.0, softLimits[1], 1e-9, "the last good pair stays");
        elevator[0].setPosition(8.0);
        assertEquals(8.0, elevator[0].getTargetInches(), 1e-9);

        type("Elevator/MinPosition", 2.0);
        loop();
        loop();
        assertEquals(2.0, softLimits[0], 1e-9, "and a good pair is used again");
        assertEquals(5.0, softLimits[1], 1e-9);
    }
}
