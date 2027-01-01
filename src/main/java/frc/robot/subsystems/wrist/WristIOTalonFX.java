package frc.robot.subsystems.wrist;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

import frc.robot.Constants;
import frc.robot.Constants.WristConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.PhoenixUtil;

/** Real + simulated hardware for the {@link Wrist} (Kraken X60, Motion Magic + cosine gravity). */
public class WristIOTalonFX implements WristIO {

    private final TalonFX motor = new TalonFX(WristConstants.MOTOR_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Wrist.foc());
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(Resolved.Wrist.foc());
    private final NeutralOut neutralRequest = new NeutralOut();
    private final SingleJointedArmSim sim;
    private final Slot0Configs appliedSlot0; // retained for live gain re-application

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Temperature> temperature;

    public WristIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = WristConstants.INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Wrist.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // The limit that binds when the wrist stalls against a hard stop or a
        // trapped game piece. See ElevatorConstants for the arithmetic.
        config.CurrentLimits.StatorCurrentLimit = Resolved.Wrist.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = WristConstants.GEAR_RATIO;
        config.Slot0.kP = WristConstants.kP;
        config.Slot0.kI = WristConstants.kI;
        config.Slot0.kD = WristConstants.kD;
        config.Slot0.kS = WristConstants.kS;
        config.Slot0.kV = Resolved.Wrist.kV();
        config.Slot0.kG = WristConstants.kG;
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        config.Slot0.GravityArmPositionOffset = WristConstants.COSINE_OFFSET_DEG / 360.0;
        config.MotionMagic.MotionMagicCruiseVelocity = Resolved.Wrist.maxVelocity() / 360.0;
        config.MotionMagic.MotionMagicAcceleration = Resolved.Wrist.maxAcceleration() / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = WristConstants.MAX_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = WristConstants.MIN_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Wrist motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Wrist.foc(), "Wrist", motor);
        PhoenixUtil.setSimMotor(WristConstants.MOTOR, motor);
        appliedSlot0 = config.Slot0;
        // Seed ONLY on a real power-up - a redeploy keeps the old position, and
        // overwriting it would move the whole coordinate system. See BootSeed.
        BootSeed.Zero zero = BootSeed.talonFX(NAME, motor.getDeviceID(), WristConstants.INVERTED,
            WristConstants.START_ANGLE, 360.0 / WristConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor.getPosition()) * 360.0)
                && BootSeed.writeStart(NAME, () -> motor.setPosition(WristConstants.START_ANGLE / 360.0).isOK())) {
            System.out.println("[Wrist] Boot: encoder seeded to START_ANGLE ("
                + WristConstants.START_ANGLE + " deg) - the wrist must be resting on its hard stop.");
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
            ? new SingleJointedArmSim(
                Resolved.Wrist.dcMotor(), WristConstants.GEAR_RATIO,
                SingleJointedArmSim.estimateMOI(WristConstants.SIM_ARM_LENGTH_METERS, WristConstants.SIM_ARM_MASS_KG),
                WristConstants.SIM_ARM_LENGTH_METERS,
                Units.degreesToRadians(WristConstants.MIN_ANGLE),
                Units.degreesToRadians(WristConstants.MAX_ANGLE),
                WristConstants.SIM_SIMULATE_GRAVITY,
                Units.degreesToRadians(WristConstants.START_ANGLE))
            : null;
    }

    @Override
    public void updateInputs(WristIOInputs inputs) {
        if (sim != null) {
            var simState = motor.getSimState();
            simState.setSupplyVoltage(RobotController.getBatteryVoltage());
            sim.setInputVoltage(simState.getMotorVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            // The rotor counts from where it stood at power-up. The seed adds START_ANGLE.
            simState.setRawRotorPosition((Units.radiansToRotations(sim.getAngleRads())
                - WristConstants.START_ANGLE / 360.0) * WristConstants.GEAR_RATIO);
            simState.setRotorVelocity(Units.radiansToRotations(sim.getVelocityRadPerSec()) * WristConstants.GEAR_RATIO);
        }
        inputs.connected = BaseStatusSignal.refreshAll(position, velocity, appliedVolts, supplyCurrent).isOK();
        inputs.restarted = PhoenixUtil.restarted(motor);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        temperature.refresh();
        inputs.positionDeg = position.getValueAsDouble() * 360.0;
        inputs.velocityDegPerSec = velocity.getValueAsDouble() * 360.0;
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
        inputs.temperatureCelsius = temperature.getValueAsDouble();
    }

    @Override public void setAngle(double degrees) { motor.setControl(positionRequest.withPosition(degrees / 360.0)); }
    @Override public void setDutyCycle(double output) { motor.setControl(dutyCycleRequest.withOutput(output)); }
    @Override public void setNeutral() { motor.setControl(neutralRequest); }
    @Override public void resetPosition(double degrees) { motor.setPosition(degrees / 360.0, 0.0); }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {
        appliedSlot0.kP = kP;
        appliedSlot0.kI = kI;
        appliedSlot0.kD = kD;
        appliedSlot0.kS = kS;
        appliedSlot0.kV = kV;
        appliedSlot0.kG = kG;
        PhoenixUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(appliedSlot0));
    }

    @Override
    public void setMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {
        MotionMagicConfigs profile = new MotionMagicConfigs();
        profile.MotionMagicCruiseVelocity = maxVelocityDegPerSec / 360.0;
        profile.MotionMagicAcceleration = maxAccelDegPerSec2 / 360.0;
        PhoenixUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(profile));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }

    @Override
    public void setSoftLimits(double minDegrees, double maxDegrees) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = maxDegrees / 360.0;
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = minDegrees / 360.0;
        limits.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }
}
