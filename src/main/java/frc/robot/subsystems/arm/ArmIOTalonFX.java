package frc.robot.subsystems.arm;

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
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.PhoenixUtil;

/**
 * Real (and simulated) hardware for the {@link Arm}: one Kraken X60 / TalonFX
 * with Motion Magic and cosine gravity compensation.
 *
 * This single class serves REAL and SIM. On a laptop it advances a
 * {@link SingleJointedArmSim} through the TalonFX simulation state, so the exact
 * same closed-loop firmware runs in sim as on the robot. (REPLAY does not use
 * this class at all - it uses a no-op {@link ArmIO}.)
 */
public class ArmIOTalonFX implements ArmIO {

    private final TalonFX motor = new TalonFX(ArmConstants.MOTOR_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Arm.foc());
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(Resolved.Arm.foc());
    private final NeutralOut neutralRequest = new NeutralOut();

    // Cached status signals: fixed rates set in the constructor, batch-refreshed
    // in updateInputs (see ModuleIOTalonFX for the pattern).
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Temperature> temperature;

    private final SingleJointedArmSim sim;
    private final Slot0Configs appliedSlot0; // retained for live gain re-application

    public ArmIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = ArmConstants.INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Arm.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // The limit that matters when the arm runs into a hard stop: the supply
        // limit never binds at a stall. See ElevatorConstants for the arithmetic.
        config.CurrentLimits.StatorCurrentLimit = Resolved.Arm.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = ArmConstants.GEAR_RATIO;
        config.Slot0.kP = ArmConstants.kP;
        config.Slot0.kI = ArmConstants.kI;
        config.Slot0.kD = ArmConstants.kD;
        config.Slot0.kS = ArmConstants.kS;
        config.Slot0.kV = Resolved.Arm.kV();
        config.Slot0.kG = ArmConstants.kG;
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        // Makes (angle + offset) == 0 at HORIZONTAL, so Arm_Cosine is correct even
        // when the mechanical zero is not horizontal (see Constants).
        config.Slot0.GravityArmPositionOffset = ArmConstants.COSINE_OFFSET_DEG / 360.0;
        config.MotionMagic.MotionMagicCruiseVelocity = Resolved.Arm.maxVelocity() / 360.0;
        config.MotionMagic.MotionMagicAcceleration = Resolved.Arm.maxAcceleration() / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ArmConstants.MAX_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ArmConstants.MIN_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Arm motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Arm.foc(), "Arm", motor);
        PhoenixUtil.setSimMotor(ArmConstants.MOTOR, motor);
        appliedSlot0 = config.Slot0;
        // Seed the encoder ONLY on a real power-up. A redeploy keeps the old
        // position, and overwriting it with START_ANGLE would move the whole
        // coordinate system - see BootSeed.
        BootSeed.Zero zero = BootSeed.talonFX(NAME, motor.getDeviceID(), ArmConstants.INVERTED,
            ArmConstants.START_ANGLE, 360.0 / ArmConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor.getPosition()) * 360.0)
                && BootSeed.writeStart(NAME, () -> motor.setPosition(ArmConstants.START_ANGLE / 360.0).isOK())) {
            System.out.println("[Arm] Boot: encoder seeded to START_ANGLE ("
                + ArmConstants.START_ANGLE + " deg) - the arm must be resting on its hard stop.");
        }

        position = motor.getPosition();
        velocity = motor.getVelocity();
        appliedVolts = motor.getMotorVoltage();
        supplyCurrent = motor.getSupplyCurrent();
        temperature = motor.getDeviceTemp();
        // 50 Hz control-relevant signals, 4 Hz temperature, everything else silenced
        // so a dozen mechanism Talons don't saturate the rio CAN bus.
        BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, velocity, appliedVolts, supplyCurrent);
        temperature.setUpdateFrequency(4.0);
        motor.optimizeBusUtilization();

        sim = RobotBase.isSimulation()
            ? new SingleJointedArmSim(
                Resolved.Arm.dcMotor(),
                ArmConstants.GEAR_RATIO,
                SingleJointedArmSim.estimateMOI(ArmConstants.SIM_ARM_LENGTH_METERS, ArmConstants.SIM_ARM_MASS_KG),
                ArmConstants.SIM_ARM_LENGTH_METERS,
                Units.degreesToRadians(ArmConstants.MIN_ANGLE),
                Units.degreesToRadians(ArmConstants.MAX_ANGLE),
                ArmConstants.SIM_SIMULATE_GRAVITY,
                Units.degreesToRadians(ArmConstants.START_ANGLE))
            : null;
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        if (sim != null) {
            var simState = motor.getSimState();
            simState.setSupplyVoltage(RobotController.getBatteryVoltage());
            sim.setInputVoltage(simState.getMotorVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            // The rotor counts from where it stood at power-up. The seed adds START_ANGLE.
            simState.setRawRotorPosition((Units.radiansToRotations(sim.getAngleRads())
                - ArmConstants.START_ANGLE / 360.0) * ArmConstants.GEAR_RATIO);
            simState.setRotorVelocity(Units.radiansToRotations(sim.getVelocityRadPerSec()) * ArmConstants.GEAR_RATIO);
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

    @Override
    public void setAngle(double degrees) {
        motor.setControl(positionRequest.withPosition(degrees / 360.0));
    }

    @Override
    public void setDutyCycle(double output) {
        motor.setControl(dutyCycleRequest.withOutput(output));
    }

    @Override
    public void setNeutral() {
        motor.setControl(neutralRequest);
    }

    @Override
    public void resetPosition(double degrees) {
        // Zero timeout: fire-and-forget so a runtime re-seed never blocks the loop.
        motor.setPosition(degrees / 360.0, 0.0);
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {
        appliedSlot0.kP = kP;
        appliedSlot0.kI = kI;
        appliedSlot0.kD = kD;
        appliedSlot0.kS = kS;
        appliedSlot0.kV = kV;
        appliedSlot0.kG = kG;
        PhoenixUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(appliedSlot0));
    }

    @Override
    public void setMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {
        MotionMagicConfigs profile = new MotionMagicConfigs();
        profile.MotionMagicCruiseVelocity = maxVelocityDegPerSec / 360.0;
        profile.MotionMagicAcceleration = maxAccelDegPerSec2 / 360.0;
        PhoenixUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(profile));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }

    @Override
    public void setSoftLimits(double minDegrees, double maxDegrees) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = maxDegrees / 360.0;
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = minDegrees / 360.0;
        limits.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }
}
