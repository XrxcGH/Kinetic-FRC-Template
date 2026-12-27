package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.Constants.ElevatorConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;

/**
 * An elevator SysId test ends by itself, and the motor gets 0 volts however it
 * ends. The elevator here is a perfect one: 2 inches per second for each volt.
 */
class ElevatorSysIdTest {

    private double volts;
    private boolean neutral; // told to let go, and not only to push with 0 volts
    private double inches;
    private Elevator elevator;

    @BeforeEach
    void build() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setTest(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        elevator = new Elevator(new ElevatorIO() {
            @Override public void setVolts(double v) { volts = v; neutral = false; }
            @Override public void setNeutral() { volts = 0.0; neutral = true; }

            @Override
            public void updateInputs(ElevatorIOInputs in) {
                inches += 2.0 * volts * Constants.LOOP_PERIOD_SECS;
                in.positionInches = inches;
            }
        });
    }

    @AfterEach
    void close() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    private void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / Constants.LOOP_PERIOD_SECS); i++) {
            SimHooks.stepTiming(Constants.LOOP_PERIOD_SECS);
            CommandScheduler.getInstance().run();
            elevator.periodic();
        }
    }

    @Test
    void theDynamicTestEndsAtTheTravelLimit() {
        CommandScheduler.getInstance().schedule(elevator.sysIdDynamic(Direction.kForward));
        run(10.0);
        assertEquals(0.0, volts);
        assertEquals(ElevatorConstants.SYSID_MAX_TRAVEL_INCHES, inches, 1.0);
    }

    @Test
    void theSlowTestEndsByItselfToo() {
        CommandScheduler.getInstance().schedule(elevator.sysIdQuasistatic(Direction.kForward));
        run(10.0);
        assertEquals(0.0, volts);
        assertTrue(inches <= ElevatorConstants.SYSID_MAX_TRAVEL_INCHES + 1.0, "rose " + inches);
    }

    @Test
    void cancelingStopsTheMotor() {
        Command test = elevator.sysIdDynamic(Direction.kForward);
        CommandScheduler.getInstance().schedule(test);
        run(0.3);
        assertTrue(volts > 0.0 && inches > 0.5, volts + " V, " + inches + " in");
        test.cancel();
        run(0.04);
        assertEquals(0.0, volts);
        assertTrue(neutral, "the test is over, so the elevator is stopped");
    }
}
