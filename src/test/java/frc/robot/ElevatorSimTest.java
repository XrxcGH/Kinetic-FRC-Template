package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;

import frc.robot.Constants.ElevatorConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;

/**
 * Sim-wiring check for an AdvantageKit IO mechanism: constructs the Elevator with
 * its {@link ElevatorIOTalonFX} (which advances an {@code ElevatorSim} in
 * {@code updateInputs}), drives it open- and closed-loop through the subsystem's
 * {@code periodic()}, and verifies the whole path runs without error and keeps the
 * carriage FINITE and within its soft limits.
 *
 * It deliberately does NOT assert precise sim MOTION: the Phoenix 6 TalonFX
 * simulation feeds its rotor state through the HAL, whose interaction with the
 * stepped unit-test clock is not frame-deterministic (the exact height after N
 * steps varies run-to-run). Verify real motion interactively with
 * {@code ./gradlew simulateJava} and on the robot. This test is the regression net
 * that catches a broken IO/config/wiring change.
 */
class ElevatorSimTest {

    private Elevator elevator;

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        elevator = new Elevator(new ElevatorIOTalonFX());
    }

    @AfterEach
    void teardown() {
        SimHooks.resumeTiming();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        HAL.shutdown();
    }

    private void step() {
        DriverStationSim.notifyNewData();
        elevator.periodic();
        SimHooks.stepTiming(0.02);
    }

    private void assertBounded() {
        double position = elevator.getPositionInches();
        assertTrue(Double.isFinite(position), "position must be finite, was " + position);
        assertTrue(position >= ElevatorConstants.MIN_POSITION - 2.0
                && position <= ElevatorConstants.MAX_POSITION + 2.0,
            "position must stay within the soft limits (+/-2in), was " + position);
    }

    @Test
    void simRunsBoundedThroughOpenAndClosedLoop() {
        assertDoesNotThrow(() -> {
            // Open-loop: full manual up-stick for 2 s.
            for (int i = 0; i < 100; i++) {
                elevator.setManual(1.0);
                step();
            }
            assertBounded();

            // Closed-loop: command a mid preset and hold for 2 s.
            elevator.setGoal(ElevatorConstants.Preset.MID);
            for (int i = 0; i < 100; i++) {
                step();
            }
            assertBounded();

            // Release/hold the current height for 2 s.
            elevator.holdCurrentPosition();
            for (int i = 0; i < 100; i++) {
                step();
            }
            assertBounded();
        });
    }
}
