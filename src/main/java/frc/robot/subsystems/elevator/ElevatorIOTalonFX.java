package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

import frc.robot.Constants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.PhoenixUtil;

/**
 * Real + simulated hardware for the {@link Elevator}: two Kraken X60 / TalonFX,
 * the right following the left, with Motion Magic and static gravity comp. The
 * sensor reads in DRUM rotations; this class converts to/from inches.
 */
public class ElevatorIOTalonFX implements ElevatorIO {

    private final TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Elevator.foc());
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(Resolved.Elevator.foc());
    private final NeutralOut neutralRequest = new NeutralOut();
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(Resolved.Elevator.foc());
    private final ElevatorSim sim;
    private Slot0Configs appliedSlot0; // retained for live gain re-application

    // Cached status signals: registered at fixed rates in the constructor and
    // batch-refreshed in updateInputs (see ModuleIOTalonFX for the pattern).
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> leaderSupplyCurrent;
    private final StatusSignal<Temperature> temperature;
    private final StatusSignal<Angle> followerPosition;
    private final StatusSignal<Current> followerSupplyCurrent;

    private static final double SIM_DRUM_RADIUS_METERS =
        Units.inchesToMeters(ElevatorConstants.INCHES_PER_DRUM_ROTATION) / (2.0 * Math.PI);

    public ElevatorIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = ElevatorConstants.LEADER_INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Elevator.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = Resolved.Elevator.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO;
        config.Slot0.kP = ElevatorConstants.kP;
        config.Slot0.kI = ElevatorConstants.kI;
        config.Slot0.kD = ElevatorConstants.kD;
        config.Slot0.kS = ElevatorConstants.kS;
        config.Slot0.kV = Resolved.Elevator.kV();
        config.Slot0.kG = ElevatorConstants.kG;
        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        config.MotionMagic.MotionMagicCruiseVelocity = inchesToRotations(Resolved.Elevator.maxVelocity());
        config.MotionMagic.MotionMagicAcceleration = inchesToRotations(Resolved.Elevator.maxAcceleration());
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = inchesToRotations(ElevatorConstants.MAX_POSITION);
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = inchesToRotations(ElevatorConstants.MIN_POSITION);
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        PhoenixUtil.tryUntilOk(5, "Elevator leader " + leader.getDeviceID(), () -> leader.getConfigurator().apply(config));
        // A follower stops at its OWN soft limits too. Only the leader's may decide, or a follower with another
        // count does not help any more.
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        // The Follower request sets the direction of the follower, and turns its count around with it. The same
        // direction here means that it always counts like the leader, also when it is opposed.
        config.MotorOutput.Inverted = ElevatorConstants.LEADER_INVERTED != ElevatorConstants.FOLLOWER_OPPOSES_LEADER
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        PhoenixUtil.tryUntilOk(5, "Elevator follower " + follower.getDeviceID(), () -> follower.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Elevator.foc(), "Elevator", leader, follower);
        PhoenixUtil.setSimMotor(ElevatorConstants.MOTOR, leader, follower);
        appliedSlot0 = config.Slot0;
        // Seed ONLY on a real power-up - see BootSeed. Zeroing a raised carriage
        // after a redeploy moves MIN_POSITION and MAX_POSITION up with it, so the
        // soft limits stop protecting the top of the travel.
        BootSeed.Zero zero = BootSeed.talonFX(NAME, leader.getDeviceID(), ElevatorConstants.LEADER_INVERTED,
            0.0, rotationsToInches(1.0 / ElevatorConstants.GEAR_RATIO), Constants.REDEPLOY_DETECT_INCHES, "in");
        if (BootSeed.isFreshPowerCycle(zero, rotationsToInches(BootSeed.firstReading(leader.getPosition())))
                && BootSeed.writeStart(NAME, () -> leader.setPosition(0).isOK())) {
            // The leader alone says where the elevator is, and the follower copies its power. So when the follower does
            // not take this 0, it gets an alert, and the elevator works. But the two counts are compared: a follower
            // that loses power while the elevator is up counts from 0 there, and the elevator stops until it is
            // lowered and the whole robot was turned off and on (Elevator.mustStop).
            PhoenixUtil.tryUntilOk(5, "Elevator follower " + follower.getDeviceID(), () -> follower.setPosition(0));
            System.out.println("[Elevator] Boot: encoders zeroed - the carriage must be fully lowered.");
        }
        follower.setControl(new Follower(ElevatorConstants.LEADER_ID,
            ElevatorConstants.FOLLOWER_OPPOSES_LEADER ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

        position = leader.getPosition();
        velocity = leader.getVelocity();
        appliedVolts = leader.getMotorVoltage();
        leaderSupplyCurrent = leader.getSupplyCurrent();
        temperature = leader.getDeviceTemp();
        followerPosition = follower.getPosition();
        followerSupplyCurrent = follower.getSupplyCurrent();
        // 50 Hz for control-relevant signals, 4 Hz for temperature, everything else
        // silenced - a dozen mechanism Talons would otherwise saturate the rio bus.
        BaseStatusSignal.setUpdateFrequencyForAll(50.0,
            position, velocity, appliedVolts, leaderSupplyCurrent, followerPosition, followerSupplyCurrent);
        temperature.setUpdateFrequency(4.0);
        // The follower copies the leader's output from these three, so they must stay fast.
        BaseStatusSignal.setUpdateFrequencyForAll(100.0, leader.getDutyCycle(), appliedVolts, leader.getTorqueCurrent());
        leader.optimizeBusUtilization();
        follower.optimizeBusUtilization();

        sim = RobotBase.isSimulation()
            ? new ElevatorSim(
                Resolved.Elevator.dcMotor(), ElevatorConstants.GEAR_RATIO, ElevatorConstants.SIM_CARRIAGE_MASS_KG,
                SIM_DRUM_RADIUS_METERS,
                Units.inchesToMeters(ElevatorConstants.MIN_POSITION),
                Units.inchesToMeters(ElevatorConstants.MAX_POSITION),
                true, Units.inchesToMeters(ElevatorConstants.MIN_POSITION))
            : null;
    }

    private static double inchesToRotations(double inches) { return inches / ElevatorConstants.INCHES_PER_DRUM_ROTATION; }
    private static double rotationsToInches(double rot) { return rot * ElevatorConstants.INCHES_PER_DRUM_ROTATION; }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        if (sim != null) {
            var leaderSim = leader.getSimState();
            var followerSim = follower.getSimState();
            leaderSim.setSupplyVoltage(RobotController.getBatteryVoltage());
            followerSim.setSupplyVoltage(RobotController.getBatteryVoltage());
            sim.setInput(leaderSim.getMotorVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            double rotorPos = inchesToRotations(Units.metersToInches(sim.getPositionMeters())) * ElevatorConstants.GEAR_RATIO;
            double rotorVel = inchesToRotations(Units.metersToInches(sim.getVelocityMetersPerSecond())) * ElevatorConstants.GEAR_RATIO;
            leaderSim.setRawRotorPosition(rotorPos);
            leaderSim.setRotorVelocity(rotorVel);
            double way = ElevatorConstants.FOLLOWER_OPPOSES_LEADER ? -1.0 : 1.0;
            followerSim.setRawRotorPosition(way * rotorPos);
            followerSim.setRotorVelocity(way * rotorVel);
        }
        inputs.leaderConnected = BaseStatusSignal.refreshAll(
            position, velocity, appliedVolts, leaderSupplyCurrent).isOK();
        inputs.leaderRestarted = PhoenixUtil.restarted(leader);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        inputs.followerRestarted = PhoenixUtil.restarted(follower);
        inputs.followerConnected = BaseStatusSignal.refreshAll(
            followerPosition, followerSupplyCurrent).isOK();
        temperature.refresh();
        inputs.positionInches = rotationsToInches(position.getValueAsDouble());
        inputs.followerPositionInches = rotationsToInches(followerPosition.getValueAsDouble()); // it counts like the leader
        inputs.velocityInchesPerSec = rotationsToInches(velocity.getValueAsDouble());
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.leaderSupplyCurrentAmps = leaderSupplyCurrent.getValueAsDouble();
        inputs.followerSupplyCurrentAmps = followerSupplyCurrent.getValueAsDouble();
        inputs.temperatureCelsius = temperature.getValueAsDouble();
    }

    @Override public void setPosition(double inches) { leader.setControl(positionRequest.withPosition(inchesToRotations(inches))); }
    @Override public void setDutyCycle(double output) { leader.setControl(dutyCycleRequest.withOutput(output)); }
    @Override public void setNeutral() { leader.setControl(neutralRequest); }
    @Override public void resetPosition(double inches) { leader.setPosition(inchesToRotations(inches), 0.0); follower.setPosition(inchesToRotations(inches), 0.0); }
    @Override public void setVolts(double volts) { leader.setControl(voltageRequest.withOutput(volts)); }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {
        appliedSlot0.kP = kP;
        appliedSlot0.kI = kI;
        appliedSlot0.kD = kD;
        appliedSlot0.kS = kS;
        appliedSlot0.kV = kV;
        appliedSlot0.kG = kG;
        PhoenixUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceID(), () -> leader.getConfigurator().apply(appliedSlot0));
        PhoenixUtil.tryUntilOk(3, "Elevator follower " + follower.getDeviceID(), () -> follower.getConfigurator().apply(appliedSlot0));
    }

    @Override
    public void setMotionProfile(double maxVelocityInchesPerSec, double maxAccelInchesPerSec2) {
        MotionMagicConfigs profile = new MotionMagicConfigs();
        profile.MotionMagicCruiseVelocity = inchesToRotations(maxVelocityInchesPerSec);
        profile.MotionMagicAcceleration = inchesToRotations(maxAccelInchesPerSec2);
        PhoenixUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceID(), () -> leader.getConfigurator().apply(profile));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        // BOTH motors: the follower carries its own share of the load, so a limit
        // applied only to the leader protects half the elevator.
        PhoenixUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceID(), () -> leader.getConfigurator().apply(limits));
        PhoenixUtil.tryUntilOk(3, "Elevator follower " + follower.getDeviceID(), () -> follower.getConfigurator().apply(limits));
    }

    @Override
    public void setSoftLimits(double minInches, double maxInches) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = inchesToRotations(maxInches);
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = inchesToRotations(minInches);
        limits.ReverseSoftLimitEnable = true;
        // Only the leader: the constructor turned the follower's limits off, and says why.
        PhoenixUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceID(), () -> leader.getConfigurator().apply(limits));
    }
}
