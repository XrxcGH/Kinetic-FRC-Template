package frc.robot.subsystems.indexer;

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

import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.PhoenixUtil;

/** Real hardware for the {@link Indexer}: one Kraken X60 roller (open loop). */
public class IndexerIOTalonFX implements IndexerIO {

    private final TalonFX motor = new TalonFX(IndexerConstants.MOTOR_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final DutyCycleOut request = new DutyCycleOut(0).withEnableFOC(Resolved.Indexer.foc());

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;

    public IndexerIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = IndexerConstants.INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Indexer.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // A game piece stuck in the indexer stalls this motor; the supply limit
        // never binds there. See ElevatorConstants.
        config.CurrentLimits.StatorCurrentLimit = Resolved.Indexer.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Indexer motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Indexer.foc(), "Indexer", motor);

        velocity = motor.getVelocity();
        appliedVolts = motor.getMotorVoltage();
        supplyCurrent = motor.getSupplyCurrent();
        BaseStatusSignal.setUpdateFrequencyForAll(50.0, velocity, appliedVolts, supplyCurrent);
        motor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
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
        PhoenixUtil.tryUntilOk(3, "Indexer motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(limits));
    }
}
