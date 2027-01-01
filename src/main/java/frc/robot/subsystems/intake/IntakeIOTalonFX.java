package frc.robot.subsystems.intake;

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
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.PhoenixUtil;

/** Real + simulated hardware for the {@link Intake}: Kraken X60 pivot + Kraken X60 roller. */
public class IntakeIOTalonFX implements IntakeIO {

    private final TalonFX pivot = new TalonFX(IntakeConstants.PIVOT_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final TalonFX roller = new TalonFX(IntakeConstants.ROLLER_ID, SwerveConstants.CAN_BUS_HANDLE);
    private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.IntakePivot.foc());
    private final DutyCycleOut rollerRequest = new DutyCycleOut(0).withEnableFOC(Resolved.IntakeRoller.foc());
    private final NeutralOut pivotNeutral = new NeutralOut();
    private final SingleJointedArmSim pivotSim;
    private Slot0Configs appliedPivotSlot0; // retained for live gain re-application

    // Cached status signals (fixed rates + batched refresh; see ModuleIOTalonFX).
    private final StatusSignal<Angle> pivotPosition;
    private final StatusSignal<AngularVelocity> pivotVelocity;
    private final StatusSignal<Voltage> pivotAppliedVolts;
    private final StatusSignal<Current> pivotSupplyCurrent;
    private final StatusSignal<Voltage> rollerAppliedVolts;
    private final StatusSignal<Current> rollerSupplyCurrent;
    private final StatusSignal<Current> rollerStatorCurrent; // jam detection
    private final StatusSignal<AngularVelocity> rollerVelocity; // jam detection

    public IntakeIOTalonFX() {
        configurePivot();
        configureRoller();
        // Seed ONLY on a real power-up - a redeploy with the intake deployed
        // would otherwise call "down" the retracted angle. See BootSeed.
        BootSeed.Zero zero = BootSeed.talonFX(NAME, pivot.getDeviceID(), IntakeConstants.PIVOT_INVERTED,
            IntakeConstants.PIVOT_START_ANGLE, 360.0 / IntakeConstants.PIVOT_GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(pivot.getPosition()) * 360.0)
                && BootSeed.writeStart(NAME, () -> pivot.setPosition(IntakeConstants.PIVOT_START_ANGLE / 360.0).isOK())) {
            System.out.println("[Intake] Boot: pivot encoder seeded to PIVOT_START_ANGLE ("
                + IntakeConstants.PIVOT_START_ANGLE + " deg) - the intake must be resting on its hard stop.");
        }

        pivotPosition = pivot.getPosition();
        pivotVelocity = pivot.getVelocity();
        pivotAppliedVolts = pivot.getMotorVoltage();
        pivotSupplyCurrent = pivot.getSupplyCurrent();
        rollerAppliedVolts = roller.getMotorVoltage();
        rollerSupplyCurrent = roller.getSupplyCurrent();
        rollerStatorCurrent = roller.getStatorCurrent();
        rollerVelocity = roller.getVelocity();
        BaseStatusSignal.setUpdateFrequencyForAll(50.0,
            pivotPosition, pivotVelocity, pivotAppliedVolts, pivotSupplyCurrent,
            rollerAppliedVolts, rollerSupplyCurrent, rollerStatorCurrent, rollerVelocity);
        pivot.optimizeBusUtilization();
        roller.optimizeBusUtilization();

        pivotSim = RobotBase.isSimulation()
            ? new SingleJointedArmSim(
                Resolved.IntakePivot.dcMotor(), IntakeConstants.PIVOT_GEAR_RATIO,
                SingleJointedArmSim.estimateMOI(IntakeConstants.SIM_ARM_LENGTH_METERS, IntakeConstants.SIM_ARM_MASS_KG),
                IntakeConstants.SIM_ARM_LENGTH_METERS,
                Units.degreesToRadians(IntakeConstants.PIVOT_MIN_ANGLE),
                Units.degreesToRadians(IntakeConstants.PIVOT_MAX_ANGLE),
                false, Units.degreesToRadians(IntakeConstants.PIVOT_START_ANGLE))
            : null;
    }

    private void configurePivot() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = IntakeConstants.PIVOT_INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.IntakePivot.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // The pivot spends its life driving into hard stops at both ends of
        // travel, which is the exact case the supply limit cannot see.
        config.CurrentLimits.StatorCurrentLimit = Resolved.IntakePivot.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.Feedback.SensorToMechanismRatio = IntakeConstants.PIVOT_GEAR_RATIO;
        config.Slot0.kP = IntakeConstants.PIVOT_kP;
        config.Slot0.kI = IntakeConstants.PIVOT_kI;
        config.Slot0.kD = IntakeConstants.PIVOT_kD;
        config.Slot0.kG = IntakeConstants.PIVOT_kG;
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        config.Slot0.GravityArmPositionOffset = IntakeConstants.PIVOT_COSINE_OFFSET_DEG / 360.0;
        config.MotionMagic.MotionMagicCruiseVelocity = Resolved.IntakePivot.maxVelocity() / 360.0;
        config.MotionMagic.MotionMagicAcceleration = Resolved.IntakePivot.maxAcceleration() / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = IntakeConstants.PIVOT_MAX_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = IntakeConstants.PIVOT_MIN_ANGLE / 360.0;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Intake pivot " + pivot.getDeviceID(), () -> pivot.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.IntakePivot.foc(), "Intake pivot", pivot);
        PhoenixUtil.setSimMotor(IntakeConstants.PIVOT_MOTOR, pivot);
        appliedPivotSlot0 = config.Slot0;
    }

    private void configureRoller() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = IntakeConstants.ROLLER_INVERTED
            ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = Resolved.IntakeRoller.supplyCurrentLimit();
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        // Load-bearing for jam detection as well as for the motor: a wedged
        // roller pins AT this number, and ROLLER_STALL_CURRENT_AMPS sits below
        // it with headroom so the detector fires reliably.
        config.CurrentLimits.StatorCurrentLimit = Resolved.IntakeRoller.statorCurrentLimit();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(5, "Intake roller " + roller.getDeviceID(), () -> roller.getConfigurator().apply(config));
        PhoenixUtil.warnIfUnlicensed(Resolved.IntakeRoller.foc(), "Intake roller", roller);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        if (pivotSim != null) {
            var simState = pivot.getSimState();
            simState.setSupplyVoltage(RobotController.getBatteryVoltage());
            pivotSim.setInputVoltage(simState.getMotorVoltage());
            pivotSim.update(Constants.LOOP_PERIOD_SECS);
            // The rotor counts from where it stood at power-up. The seed adds PIVOT_START_ANGLE.
            simState.setRawRotorPosition((Units.radiansToRotations(pivotSim.getAngleRads())
                - IntakeConstants.PIVOT_START_ANGLE / 360.0) * IntakeConstants.PIVOT_GEAR_RATIO);
            simState.setRotorVelocity(Units.radiansToRotations(pivotSim.getVelocityRadPerSec()) * IntakeConstants.PIVOT_GEAR_RATIO);
        }
        inputs.pivotConnected = BaseStatusSignal.refreshAll(
            pivotPosition, pivotVelocity, pivotAppliedVolts, pivotSupplyCurrent).isOK();
        inputs.pivotRestarted = PhoenixUtil.restarted(pivot);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        inputs.pivotPositionDeg = pivotPosition.getValueAsDouble() * 360.0;
        inputs.pivotVelocityDegPerSec = pivotVelocity.getValueAsDouble() * 360.0;
        inputs.pivotAppliedVolts = pivotAppliedVolts.getValueAsDouble();
        inputs.pivotSupplyCurrentAmps = pivotSupplyCurrent.getValueAsDouble();

        // One refreshAll for all four roller signals, so the current and the
        // velocity the jam detector compares come from the same instant.
        inputs.rollerRestarted = PhoenixUtil.restarted(roller);
        inputs.rollerConnected = BaseStatusSignal.refreshAll(
            rollerAppliedVolts, rollerSupplyCurrent, rollerStatorCurrent, rollerVelocity).isOK();
        inputs.rollerAppliedVolts = rollerAppliedVolts.getValueAsDouble();
        inputs.rollerSupplyCurrentAmps = rollerSupplyCurrent.getValueAsDouble();
        inputs.rollerStatorCurrentAmps = rollerStatorCurrent.getValueAsDouble();
        inputs.rollerVelocityRps = rollerVelocity.getValueAsDouble();
    }

    @Override public void setPivotAngle(double degrees) { pivot.setControl(pivotRequest.withPosition(degrees / 360.0)); }
    @Override public void setPivotNeutral() { pivot.setControl(pivotNeutral); }
    @Override public void setRoller(double dutyCycle) { roller.setControl(rollerRequest.withOutput(dutyCycle)); }

    @Override
    public void setPivotGains(double kP, double kI, double kD, double kG) {
        appliedPivotSlot0.kP = kP;
        appliedPivotSlot0.kI = kI;
        appliedPivotSlot0.kD = kD;
        appliedPivotSlot0.kG = kG;
        PhoenixUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceID(), () -> pivot.getConfigurator().apply(appliedPivotSlot0));
    }

    @Override
    public void setPivotMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {
        MotionMagicConfigs profile = new MotionMagicConfigs();
        profile.MotionMagicCruiseVelocity = maxVelocityDegPerSec / 360.0;
        profile.MotionMagicAcceleration = maxAccelDegPerSec2 / 360.0;
        PhoenixUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceID(), () -> pivot.getConfigurator().apply(profile));
    }

    @Override
    public void setPivotSoftLimits(double minDegrees, double maxDegrees) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = maxDegrees / 360.0;
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = minDegrees / 360.0;
        limits.ReverseSoftLimitEnable = true;
        PhoenixUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceID(), () -> pivot.getConfigurator().apply(limits));
    }

    @Override
    public void setCurrentLimits(double pivotSupplyAmps, double pivotStatorAmps,
            double rollerSupplyAmps, double rollerStatorAmps) {
        PhoenixUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceID(), () ->
            pivot.getConfigurator().apply(limits(pivotSupplyAmps, pivotStatorAmps)));
        PhoenixUtil.tryUntilOk(3, "Intake roller " + roller.getDeviceID(), () ->
            roller.getConfigurator().apply(limits(rollerSupplyAmps, rollerStatorAmps)));
    }

    private static CurrentLimitsConfigs limits(double supplyAmps, double statorAmps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.SupplyCurrentLimit = supplyAmps;
        limits.SupplyCurrentLimitEnable = true;
        limits.StatorCurrentLimit = statorAmps;
        limits.StatorCurrentLimitEnable = true;
        return limits;
    }
}
