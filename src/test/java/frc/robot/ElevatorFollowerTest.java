package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import com.revrobotics.spark.SparkMax;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIONeo;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;

/** The two motors of an elevator: who stops at the travel limits, and which way each of them counts. */
class ElevatorFollowerTest {

    /** The simulated controllers answer in real time, and on a busy computer not always at the first try. */
    private static SoftwareLimitSwitchConfigs limitsOf(TalonFX motor) {
        SoftwareLimitSwitchConfigs is = new SoftwareLimitSwitchConfigs();
        boolean answered = false;
        for (int i = 0; i < 20 && !answered; i++) {
            answered = motor.getConfigurator().refresh(is, 1.0).isOK();
        }
        assertTrue(answered, "the simulated controller " + motor.getDeviceID() + " did not answer. Run the test again");
        return is;
    }

    private static void check(double min, double max) {
        try (TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID, SwerveConstants.CAN_BUS_HANDLE);
                TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID, SwerveConstants.CAN_BUS_HANDLE)) {
            SoftwareLimitSwitchConfigs is = limitsOf(leader);
            assertTrue(is.ForwardSoftLimitEnable && is.ReverseSoftLimitEnable, "the leader's limits are on");
            assertEquals(max / ElevatorConstants.INCHES_PER_DRUM_ROTATION, is.ForwardSoftLimitThreshold, 0.01);
            assertEquals(min / ElevatorConstants.INCHES_PER_DRUM_ROTATION, is.ReverseSoftLimitThreshold, 0.01);
            is = limitsOf(follower);
            assertTrue(!is.ForwardSoftLimitEnable && !is.ReverseSoftLimitEnable, "the follower's limits are off");
        }
    }

    @Test
    void onlyTheLeaderStopsAtTheTravelLimits() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        ElevatorIOTalonFX io = new ElevatorIOTalonFX();
        check(ElevatorConstants.MIN_POSITION, ElevatorConstants.MAX_POSITION);
        io.setSoftLimits(2.0, 5.0);
        check(2.0, 5.0);
        // The simulation moves the second motor whether it was told to follow or not.
        var field = ElevatorIOTalonFX.class.getDeclaredField("follower");
        field.setAccessible(true);
        Follower request = assertInstanceOf(Follower.class, ((TalonFX) field.get(io)).getAppliedControl(), "it must follow");
        assertEquals(ElevatorConstants.LEADER_ID, request.LeaderID);
        assertEquals(ElevatorConstants.FOLLOWER_OPPOSES_LEADER ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned,
            request.MotorAlignment);
    }

    /** The follower copies the leader's output from the bus, so the leader must keep sending it. */
    @Test
    void theLeaderKeepsSendingWhatTheFollowerReads() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        var field = ElevatorIOTalonFX.class.getDeclaredField("leader");
        field.setAccessible(true);
        TalonFX leader = (TalonFX) field.get(new ElevatorIOTalonFX());
        double duty = leader.getDutyCycle().getAppliedUpdateFrequency();
        double volts = leader.getMotorVoltage().getAppliedUpdateFrequency();
        double torque = leader.getTorqueCurrent().getAppliedUpdateFrequency();
        assertTrue(Math.min(duty, Math.min(volts, torque)) >= 100.0,
            "duty cycle " + duty + " Hz, voltage " + volts + " Hz, torque current " + torque + " Hz");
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
        for (int i = 0; i < 3000 && in.positionInches < 4.0; i++) {
            DriverStationSim.notifyNewData();
            Unmanaged.feedEnable(2000); // a busy computer can be late with the next one
            io.setVolts(3.0);
            io.updateInputs(in);
            Thread.sleep(20); // the simulated controllers answer in real time
        }
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        assertTrue(in.positionInches >= 4.0, "it must go up, is at " + in.positionInches);
        assertEquals(in.positionInches, in.followerPositionInches, 2.0);
    }

    /** These settings are all that makes a SPARK a follower, and which way it turns. */
    @Test
    void theSparkFollowerFollowsWithoutLimitsOfItsOwn() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        ElevatorIONeo io = new ElevatorIONeo();
        followsWithoutLimits(io);
        io.setSoftLimits(2.0, 5.0);
        followsWithoutLimits(io);
    }

    private static void followsWithoutLimits(ElevatorIONeo io) throws ReflectiveOperationException {
        var field = ElevatorIONeo.class.getDeclaredField("follower");
        field.setAccessible(true);
        var is = ((SparkMax) field.get(io)).configAccessor;
        assertEquals(ElevatorConstants.LEADER_ID, is.getFollowerModeLeaderId());
        assertEquals(ElevatorConstants.FOLLOWER_OPPOSES_LEADER, is.getFollowerModeInverted());
        assertTrue(!is.softLimit.getForwardSoftLimitEnabled() && !is.softLimit.getReverseSoftLimitEnabled(),
            "the follower's limits are off");
    }
}