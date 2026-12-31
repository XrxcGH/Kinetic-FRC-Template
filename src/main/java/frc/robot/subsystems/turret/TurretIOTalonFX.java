package frc.robot.subsystems.turret;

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
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.PhoenixUtil;

/** Real + simulated hardware for the {@link Turret} (Kraken X60, PositionVoltage, no gravity). */
public class TurretIOTalonFX implements TurretIO {

    private final TalonFX motor = new TalonFX(TurretConstants.MOTOR_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Turret.foc());
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0).withEnableFOC(Resolved.Turret.foc());
    private final NeutralOut neutralRequest = new NeutralOut();
    private final DCMotorSim sim;
    private final Slot0Configs appliedSlot0; // retained for live gain re-application

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Temperature> temperature;

    public TurretIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = TurretConstants.INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Turret.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // A turret pinned against its wire-wrap stop stalls until someone
        // notices; the supply limit never binds there. See ElevatorConstants.
        config.CurrentLimits.StatorCurrentLimit = Resolved.Turret.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = TurretConstants.GEAR_RATIO;
        config.Slot0.kP = TurretConstants.kP;
        config.Slot0.kI = TurretConstants.kI;
        config.Slot0.kD = TurretConstants.kD;
        config.Slot0.kS = TurretConstants.kS;
        config.Slot0.kV = Resolved.Turret.kV();
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = TurretConstants.MAX_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = TurretConstants.MIN_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Turret motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Turret.foc(), "Turret", motor);
        PhoenixUtil.setSimMotor(TurretConstants.MOTOR, motor);
        appliedSlot0 = config.Slot0;
        // Seed ONLY on a real power-up. Redeploying after a session spent aimed
        // sideways would otherwise call that direction "straight ahead", and
        // every shot for the rest of the power cycle misses the same way. See
        // BootSeed.
        BootSeed.Zero zero = BootSeed.talonFX(NAME, motor.getDeviceID(), TurretConstants.INVERTED,
            0.0, 360.0 / TurretConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor.getPosition()) * 360.0)
                && BootSeed.writeStart(NAME, () -> motor.setPosition(0).isOK())) {
            System.out.println("[Turret] Boot: encoder seeded to 0 deg - the turret must be pointing straight ahead.");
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
                LinearSystemId.createDCMotorSystem(
                    Resolved.Turret.dcMotor(), TurretConstants.SIM_MOI_KG_M2, TurretConstants.GEAR_RATIO),
                Resolved.Turret.dcMotor())
            : null;
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        if (sim != null) {
            var simState = motor.getSimState();
            simState.setSupplyVoltage(RobotController.getBatteryVoltage());
            sim.setInputVoltage(simState.getMotorVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            simState.setRawRotorPosition(Units.radiansToRotations(sim.getAngularPositionRad()) * TurretConstants.GEAR_RATIO);
            simState.setRotorVelocity(Units.radiansToRotations(sim.getAngularVelocityRadPerSec()) * TurretConstants.GEAR_RATIO);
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
    public void setAngle(double degrees, double velocityRps) {
        // The speed goes along as volts, not in the request's Velocity field: that field has
        // steps of 1/16 rotation per second, and for a turret that is 22 degrees per second.
        // With Velocity at 0 the controller's kD brakes every movement, so that is added back.
        double feedforwardVolts = appliedSlot0.kS * TurretIO.frictionShare(velocityRps)
            + (appliedSlot0.kV + appliedSlot0.kD) * velocityRps;
        motor.setControl(positionRequest.withPosition(degrees / 360.0).withFeedForward(feedforwardVolts));
    }

    @Override public void setDutyCycle(double output) { motor.setControl(dutyCycleRequest.withOutput(output)); }
    @Override public void setNeutral() { motor.setControl(neutralRequest); }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV) {
        appliedSlot0.kP = kP;
        appliedSlot0.kI = kI;
        appliedSlot0.kD = kD;
        appliedSlot0.kS = kS;
        appliedSlot0.kV = kV;
        PhoenixUtil.tryUntilOk(3, "Turret motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(appliedSlot0));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Turret motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }

    @Override
    public void setSoftLimits(double minDegrees, double maxDegrees) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = maxDegrees / 360.0;
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = minDegrees / 360.0;
        limits.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Turret motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }
}
