package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.hardware.TalonFX;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;

/** The two motors of a TalonFX elevator: who stops at the travel limits, and which way each of them counts. */
class ElevatorFollowerTest {

    private static void check(double min, double max) {
        SoftwareLimitSwitchConfigs is = new SoftwareLimitSwitchConfigs();
        try (TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID, SwerveConstants.CAN_BUS_HANDLE);
                TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID, SwerveConstants.CAN_BUS_HANDLE)) {
            assertTrue(leader.getConfigurator().refresh(is, 1.0).isOK());
            assertTrue(is.ForwardSoftLimitEnable && is.ReverseSoftLimitEnable, "the leader's limits are on");
            assertEquals(max / ElevatorConstants.INCHES_PER_DRUM_ROTATION, is.ForwardSoftLimitThreshold, 0.01);
            assertEquals(min / ElevatorConstants.INCHES_PER_DRUM_ROTATION, is.ReverseSoftLimitThreshold, 0.01);
            assertTrue(follower.getConfigurator().refresh(is, 1.0).isOK());
            assertTrue(!is.ForwardSoftLimitEnable && !is.ReverseSoftLimitEnable, "the follower's limits are off");
        }
    }

    @Test
    void onlyTheLeaderStopsAtTheTravelLimits() {
        assertTrue(HAL.initialize(500, 0));
        ElevatorIOTalonFX io = new ElevatorIOTalonFX();
        check(ElevatorConstants.MIN_POSITION, ElevatorConstants.MAX_POSITION);
        io.setSoftLimits(2.0, 5.0);
        check(2.0, 5.0);
    }

    /** With FOLLOWER_OPPOSES_LEADER the follower turns the other way, but a TalonFX follower counts like its leader. */
    @Test
    void bothMotorsCountTheSameWay() throws InterruptedException {
        assumeTrue(!ElevatorConstants.LEADER_INVERTED, "the simulated elevator goes up only with a leader that is not inverted");
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        ElevatorIOTalonFX io = new ElevatorIOTalonFX();
        ElevatorIO.ElevatorIOInputs in = new ElevatorIO.ElevatorIOInputs();
        for (int i = 0; i < 500 && in.positionInches < 4.0; i++) {
            DriverStationSim.notifyNewData();
            io.setVolts(3.0);
            io.updateInputs(in);
            Thread.sleep(20); // the simulated controllers answer in real time
        }
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        assertTrue(in.positionInches >= 4.0, "it must go up, is at " + in.positionInches);
        assertEquals(in.positionInches, in.followerPositionInches, 2.0);
    }
}