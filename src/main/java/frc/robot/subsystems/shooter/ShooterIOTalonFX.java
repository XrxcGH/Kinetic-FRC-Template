package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.PhoenixUtil;

/** Real + simulated hardware for the {@link Shooter}: two Kraken X60 flywheels, VelocityVoltage. */
public class ShooterIOTalonFX implements ShooterIO {

    private final TalonFX top = new TalonFX(ShooterConstants.TOP_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final TalonFX bottom = new TalonFX(ShooterConstants.BOTTOM_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Shooter.foc());
    private final NeutralOut neutralRequest = new NeutralOut();
    private final FlywheelSim topSim;
    private final FlywheelSim bottomSim;

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<AngularVelocity> topVelocity;
    private final StatusSignal<Voltage> topAppliedVolts;
    private final StatusSignal<Current> topSupplyCurrent;
    private final StatusSignal<AngularVelocity> bottomVelocity;
    private final StatusSignal<Voltage> bottomAppliedVolts;
    private final StatusSignal<Current> bottomSupplyCurrent;

    public ShooterIOTalonFX() {
        configure(top, ShooterConstants.TOP_INVERTED);
        configure(bottom, ShooterConstants.BOTTOM_INVERTED);

        topVelocity = top.getVelocity();
        topAppliedVolts = top.getMotorVoltage();
        topSupplyCurrent = top.getSupplyCurrent();
        bottomVelocity = bottom.getVelocity();
        bottomAppliedVolts = bottom.getMotorVoltage();
        bottomSupplyCurrent = bottom.getSupplyCurrent();
        BaseStatusSignal.setUpdateFrequencyForAll(50.0,
            topVelocity, topAppliedVolts, topSupplyCurrent,
            bottomVelocity, bottomAppliedVolts, bottomSupplyCurrent);
        top.optimizeBusUtilization();
        bottom.optimizeBusUtilization();

        boolean simulation = RobotBase.isSimulation();
        topSim = simulation ? makeSim() : null;
        bottomSim = simulation ? makeSim() : null;
    }

    private static FlywheelSim makeSim() {
        return new FlywheelSim(
            LinearSystemId.createFlywheelSystem(Resolved.Shooter.dcMotor(), ShooterConstants.SIM_MOI_KG_M2, ShooterConstants.GEAR_RATIO),
            Resolved.Shooter.dcMotor());
    }

    private void configure(TalonFX motor, boolean inverted) {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.Shooter.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // Protects the flywheel motor from a jammed wheel, and leaves enough
        // headroom for the hard current pull of recovering after a shot. See
        // ElevatorConstants.
        config.CurrentLimits.StatorCurrentLimit = Resolved.Shooter.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = ShooterConstants.GEAR_RATIO;
        config.Slot0.kP = ShooterConstants.kP;
        config.Slot0.kI = ShooterConstants.kI;
        config.Slot0.kD = ShooterConstants.kD;
        config.Slot0.kS = ShooterConstants.kS;
        config.Slot0.kV = Resolved.Shooter.kV();
        PhoenixUtil.tryUntilOk(5, "Shooter motor " + motor.getDeviceID(), () -> motor.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.Shooter.foc(), "Shooter", motor);
        PhoenixUtil.setSimMotor(ShooterConstants.MOTOR, motor);
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        if (topSim != null) {
            advanceSim(top, topSim);
            advanceSim(bottom, bottomSim);
        }
        inputs.topConnected = BaseStatusSignal.refreshAll(
            topVelocity, topAppliedVolts, topSupplyCurrent).isOK();
        inputs.bottomConnected = BaseStatusSignal.refreshAll(
            bottomVelocity, bottomAppliedVolts, bottomSupplyCurrent).isOK();
        inputs.topRps = topVelocity.getValueAsDouble();
        inputs.bottomRps = bottomVelocity.getValueAsDouble();
        inputs.topAppliedVolts = topAppliedVolts.getValueAsDouble();
        inputs.bottomAppliedVolts = bottomAppliedVolts.getValueAsDouble();
        inputs.topSupplyCurrentAmps = topSupplyCurrent.getValueAsDouble();
        inputs.bottomSupplyCurrentAmps = bottomSupplyCurrent.getValueAsDouble();
    }

    private void advanceSim(TalonFX motor, FlywheelSim flywheelSim) {
        var simState = motor.getSimState();
        simState.setSupplyVoltage(RobotController.getBatteryVoltage());
        flywheelSim.setInputVoltage(simState.getMotorVoltage());
        flywheelSim.update(Constants.LOOP_PERIOD_SECS);
        simState.setRotorVelocity(Units.radiansToRotations(flywheelSim.getAngularVelocityRadPerSec()) * ShooterConstants.GEAR_RATIO);
    }

    @Override
    public void setVelocity(double topRps, double bottomRps) {
        top.setControl(velocityRequest.withVelocity(topRps));
        bottom.setControl(velocityRequest.withVelocity(bottomRps));
    }

    @Override
    public void setNeutral() {
        top.setControl(neutralRequest);
        bottom.setControl(neutralRequest);
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV) {
        Slot0Configs slot0 = new Slot0Configs();
        slot0.kP = kP;
        slot0.kI = kI;
        slot0.kD = kD;
        slot0.kS = kS;
        slot0.kV = kV;
        PhoenixUtil.tryUntilOk(3, "Shooter top " + top.getDeviceID(), () -> top.getConfigurator().apply(slot0));
        PhoenixUtil.tryUntilOk(3, "Shooter bottom " + bottom.getDeviceID(), () -> bottom.getConfigurator().apply(slot0));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Shooter top " + top.getDeviceID(), () -> top.getConfigurator().apply(limits));
        PhoenixUtil.tryUntilOk(3, "Shooter bottom " + bottom.getDeviceID(), () -> bottom.getConfigurator().apply(limits));
    }
}
