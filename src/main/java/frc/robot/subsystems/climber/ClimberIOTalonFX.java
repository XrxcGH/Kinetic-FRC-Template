package frc.robot.subsystems.climber;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

import frc.robot.Constants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.PhoenixUtil;

/** Real + simulated hardware for the {@link Climber} (Kraken X60 winch, brake mode, soft limits). */
public class ClimberIOTalonFX implements ClimberIO {

    private final TalonFX motor = new TalonFX(ClimberConstants.MOTOR_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Climber.foc());
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(Resolved.Climber.foc());
    private final NeutralOut neutralRequest = new NeutralOut();
    private final DCMotorSim sim;
    private final Slot0Configs appliedSlot0; // retained for live gain re-application

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Temperature> temperature;

    public ClimberIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = ClimberConstants.INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Climber.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // A climber holding the robot's weight is a near-stalled motor, which is
        // exactly the case the supply limit cannot see. See ElevatorConstants.
        config.CurrentLimits.StatorCurrentLimit = Resolved.Climber.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = ClimberConstants.GEAR_RATIO;
        config.Slot0.kP = ClimberConstants.kP;
        config.Slot0.kI = ClimberConstants.kI;
        config.Slot0.kD = ClimberConstants.kD;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ClimberConstants.MAX_POSITION;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ClimberConstants.MIN_POSITION;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Climber motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Climber.foc(), "Climber", motor);
        PhoenixUtil.setSimMotor(ClimberConstants.MOTOR, motor);
        appliedSlot0 = config.Slot0;
        // Seed ONLY on a real power-up - see BootSeed. Zeroing a partly extended
        // winch after a redeploy moves both soft limits with it.
        BootSeed.Zero zero = BootSeed.talonFX(NAME, motor.getDeviceID(), ClimberConstants.INVERTED,
            0.0, 1.0 / ClimberConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_ROTATIONS, "rot");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor.getPosition()))
                && BootSeed.writeStart(NAME, () -> motor.setPosition(0).isOK())) {
            System.out.println("[Climber] Boot: encoder zeroed - the climber must be fully retracted.");
        }

        position = motor.getPosition();
        velocity = motor.getVelocity();
        appliedVolts = motor.getMotorVoltage();
        supplyCurrent = motor.getSupplyCurrent();
        temperature = motor.getDeviceTemp();
        BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, velocity, appliedVolts, supplyCurrent);
        temperature.setUpdateFrequency(4.0);
        motor.optimizeBusUtilization();

        sim = RobotBase.isSimulation()
            ? new DCMotorSim(
                LinearSystemId.createDCMotorSystem(Resolved.Climber.dcMotor(), 0.05, ClimberConstants.GEAR_RATIO),
                Resolved.Climber.dcMotor())
            : null;
    }

    @Override
    public void updateInputs(ClimberIOInputs inputs) {
        if (sim != null) {
            var simState = motor.getSimState();
            simState.setSupplyVoltage(RobotController.getBatteryVoltage());
            sim.setInputVoltage(simState.getMotorVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            simState.setRawRotorPosition(Units.radiansToRotations(sim.getAngularPositionRad()) * ClimberConstants.GEAR_RATIO);
            simState.setRotorVelocity(Units.radiansToRotations(sim.getAngularVelocityRadPerSec()) * ClimberConstants.GEAR_RATIO);
        }
        inputs.connected = BaseStatusSignal.refreshAll(position, velocity, appliedVolts, supplyCurrent).isOK();
        inputs.restarted = PhoenixUtil.restarted(motor);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        temperature.refresh();
        inputs.positionRotations = position.getValueAsDouble();
        inputs.velocityRps = velocity.getValueAsDouble();
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
        inputs.temperatureCelsius = temperature.getValueAsDouble();
    }

    @Override public void setPosition(double rotations) { motor.setControl(positionRequest.withPosition(rotations)); }
    @Override public void setDutyCycle(double output) { motor.setControl(dutyCycleRequest.withOutput(output)); }
    @Override public void setNeutral() { motor.setControl(neutralRequest); }

    @Override
    public void setGains(double kP, double kI, double kD) {
        appliedSlot0.kP = kP;
        appliedSlot0.kI = kI;
        appliedSlot0.kD = kD;
        PhoenixUtil.tryUntilOk(3, "Climber motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(appliedSlot0));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Climber motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }

    @Override
    public void setSoftLimits(double minRotations, double maxRotations) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = maxRotations;
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = minRotations;
        limits.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Climber motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }
}
