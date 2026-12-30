package frc.robot.subsystems.endeffector;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

import frc.robot.Constants.EndEffectorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.PhoenixUtil;

/** Real hardware for the {@link EndEffector}: one Kraken X60 roller claw (open loop). */
public class EndEffectorIOTalonFX implements EndEffectorIO {

    private final TalonFX motor = new TalonFX(EndEffectorConstants.MOTOR_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final DutyCycleOut request = new DutyCycleOut(0).withEnableFOC(Resolved.EndEffector.foc());

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;

    public EndEffectorIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = EndEffectorConstants.INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        // Brake so a held piece does not slip when the roller stops.
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.EndEffector.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // A claw holding a game piece is a stalled motor by definition, and the
        // supply limit does not bind at a stall. See ElevatorConstants.
        config.CurrentLimits.StatorCurrentLimit = Resolved.EndEffector.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "End effector motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.EndEffector.foc(), "EndEffector", motor);

        velocity = motor.getVelocity();
        appliedVolts = motor.getMotorVoltage();
        supplyCurrent = motor.getSupplyCurrent();
        BaseStatusSignal.setUpdateFrequencyForAll(50.0, velocity, appliedVolts, supplyCurrent);
        motor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(EndEffectorIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(velocity, appliedVolts, supplyCurrent).isOK();
        inputs.velocityRps = velocity.getValueAsDouble();
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    }

    @Override
    public void setDutyCycle(double output) {
        motor.setControl(request.withOutput(output));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "End effector motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }
}
