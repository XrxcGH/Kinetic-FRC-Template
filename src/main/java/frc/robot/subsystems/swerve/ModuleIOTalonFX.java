// Based on AdvantageKit's template projects: Copyright (c) 2021-2026 Littleton Robotics.
// http://github.com/Mechanical-Advantage
// BSD license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.subsystems.swerve;

import java.util.Queue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.hardware.Derived.EncoderMode;
import frc.robot.hardware.Resolved;
import frc.robot.hardware.SwerveCalibration;
import frc.robot.util.PhoenixUtil;

/**
 * Kraken X60 (TalonFX) swerve module: drive in closed-loop velocity, steer in
 * closed-loop position on the CANcoder (continuous wrap). Selected on the
 * real robot when {@link frc.robot.Constants.Hardware#DRIVE_MOTOR} is a TalonFX motor. Feeds the
 * high-frequency {@link PhoenixOdometryThread} with its position signals.
 *
 * <p>The CANcoder is fused into the steer TalonFX when
 * {@link frc.robot.Constants.Hardware#PHOENIX_PRO} is true, and a remote sensor
 * otherwise (the resolved encoder mode). A fused module whose steer TalonFX
 * reports no Pro license falls back to remote and raises an alert. Every
 * request asks for FOC exactly when the resolved drive or steer motor uses it.
 *
 * <p>The encoder offset and the two inversions come from
 * {@link SwerveCalibration}: typed, measured, or missing. A missing value is
 * written as 0 or not inverted, and the module is refused by {@code Swerve}
 * until it is measured, so that value never steers or drives it.
 */
public class ModuleIOTalonFX implements ModuleIO {

    private final TalonFX driveTalon;
    private final TalonFX turnTalon;
    private final CANcoder cancoder;

    // Cached status signals (registered with the odometry thread for position).
    private final StatusSignal<Angle> drivePosition;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveAppliedVolts;
    private final StatusSignal<Current> driveCurrent;
    private final StatusSignal<Angle> turnPosition;
    private final StatusSignal<AngularVelocity> turnVelocity;
    private final StatusSignal<Voltage> turnAppliedVolts;
    private final StatusSignal<Current> turnCurrent;
    private final StatusSignal<Angle> turnAbsolutePosition;
    private final StatusSignal<Angle> turnRotorPosition;

    private final Queue<Double> timestampQueue;
    private final Queue<Double> drivePositionQueue;
    private final Queue<Double> turnPositionQueue;

    private final VelocityVoltage driveVelocityRequest = new VelocityVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Swerve.driveFoc());
    private final VoltageOut driveVoltageRequest = new VoltageOut(0).withEnableFOC(Resolved.Swerve.driveFoc());
    private final PositionVoltage turnPositionRequest = new PositionVoltage(0).withSlot(0)
        .withEnableFOC(Resolved.Swerve.steerFoc());
    private final VoltageOut turnVoltageRequest = new VoltageOut(0).withEnableFOC(Resolved.Swerve.steerFoc());

    private final TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    private final TalonFXConfiguration turnConfig = new TalonFXConfiguration();
    private final CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();

    // Why the module must not drive ("" when every setting reached its device),
    // and when to try again.
    private String problem;
    private double nextTry = 0.0;

    public ModuleIOTalonFX(ModuleConfig cfg, SwerveCalibration.Applied cal) {
        driveTalon = new TalonFX(cfg.driveId(), SwerveConstants.CAN_BUS_HANDLE);
        turnTalon = new TalonFX(cfg.turnId(), SwerveConstants.CAN_BUS_HANDLE);
        cancoder = new CANcoder(cfg.cancoderId(), SwerveConstants.CAN_BUS_HANDLE);

        cancoderConfig.MagnetSensor.MagnetOffset = cal.deviceOffset();
        cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;

        driveConfig.MotorOutput.Inverted = inverted(cal.deviceDriveInverted());
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfig.Feedback.SensorToMechanismRatio = Resolved.Swerve.driveGearRatio();
        driveConfig.CurrentLimits.StatorCurrentLimit = Resolved.Swerve.driveCurrentLimit();
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        // Constants are V per wheel RADIAN(/s); this loop runs in wheel ROTATIONS
        // (SensorToMechanismRatio above), so scale by 2*PI rad/rot.
        driveConfig.Slot0.kS = SwerveConstants.DRIVE_kS;
        driveConfig.Slot0.kV = Resolved.Swerve.driveKv() * 2.0 * Math.PI;
        driveConfig.Slot0.kA = SwerveConstants.DRIVE_kA * 2.0 * Math.PI;
        driveConfig.Slot0.kP = SwerveConstants.DRIVE_kP * 2.0 * Math.PI;
        PhoenixUtil.warnIfUnlicensed(Resolved.Swerve.driveFoc(), "Swerve drive", driveTalon);

        turnConfig.MotorOutput.Inverted = inverted(cal.deviceTurnInverted());
        turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        turnConfig.Feedback.FeedbackRemoteSensorID = cfg.cancoderId();
        turnConfig.Feedback.FeedbackSensorSource = steerSensorSource(turnTalon);
        turnConfig.Feedback.RotorToSensorRatio = Resolved.Swerve.turnGearRatio();
        turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
        turnConfig.CurrentLimits.StatorCurrentLimit = Resolved.Swerve.steerCurrentLimit();
        turnConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        turnConfig.Slot0.kP = SwerveConstants.TURN_kP * 2.0 * Math.PI; // V/rad -> V/rot
        turnConfig.Slot0.kD = SwerveConstants.TURN_kD * 2.0 * Math.PI;
        problem = writeSettings(5);
        driveTalon.setPosition(0);
        PhoenixUtil.warnIfUnlicensed(Resolved.Swerve.steerFoc(), "Swerve steer", turnTalon);

        drivePosition = driveTalon.getPosition();
        driveVelocity = driveTalon.getVelocity();
        driveAppliedVolts = driveTalon.getMotorVoltage();
        driveCurrent = driveTalon.getSupplyCurrent();
        turnPosition = turnTalon.getPosition();
        turnVelocity = turnTalon.getVelocity();
        turnAppliedVolts = turnTalon.getMotorVoltage();
        turnCurrent = turnTalon.getSupplyCurrent();
        turnAbsolutePosition = cancoder.getAbsolutePosition();
        turnRotorPosition = turnTalon.getRotorPosition();

        // Position signals run at the odometry rate; everything else at 50 Hz.
        BaseStatusSignal.setUpdateFrequencyForAll(Resolved.Swerve.odometryFrequencyHz(), drivePosition, turnPosition);
        BaseStatusSignal.setUpdateFrequencyForAll(50.0,
            driveVelocity, driveAppliedVolts, driveCurrent, turnVelocity, turnAppliedVolts, turnCurrent, turnAbsolutePosition,
            turnRotorPosition);
        // The steer TalonFX reads these two from the bus itself. Without a rate of their own, they depend on what shares their message.
        BaseStatusSignal.setUpdateFrequencyForAll(100.0, cancoder.getPosition(), cancoder.getVelocity());
        driveTalon.optimizeBusUtilization();
        turnTalon.optimizeBusUtilization();
        cancoder.optimizeBusUtilization();

        // Register with the high-frequency odometry thread.
        timestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
        // Copies: that thread and updateInputs() must not refresh the same object.
        drivePositionQueue = PhoenixOdometryThread.getInstance().registerSignal(drivePosition.clone());
        turnPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(turnPosition.clone());
    }

    /**
     * Writes every setting into the three devices, and says which device did not
     * take them. A module with a wrong offset, direction, or gear ratio must not
     * drive, so Swerve refuses until this has worked.
     */
    private String writeSettings(int attempts) {
        if (!PhoenixUtil.tryUntilOk(attempts, () -> cancoder.getConfigurator().apply(cancoderConfig))) {
            return "CANcoder " + cancoder.getDeviceID() + " did not take its settings (the encoder offset)";
        }
        if (!PhoenixUtil.tryUntilOk(attempts, () -> driveTalon.getConfigurator().apply(driveConfig))) {
            return "drive TalonFX " + driveTalon.getDeviceID() + " did not take its settings (direction, gear ratio, "
                + "and current limit)";
        }
        if (!PhoenixUtil.tryUntilOk(attempts, () -> turnTalon.getConfigurator().apply(turnConfig))) {
            return "steer TalonFX " + turnTalon.getDeviceID() + " did not take its settings (direction, gear ratio, "
                + "and current limit)";
        }
        return "";
    }

    /**
     * Fused when the resolved mode says so and the steer TalonFX is licensed;
     * remote otherwise. Phoenix also falls back on its own, but choosing here
     * makes the log and the alert say which one is running.
     */
    private static FeedbackSensorSourceValue steerSensorSource(TalonFX turn) {
        if (Resolved.Swerve.encoderMode() != EncoderMode.FUSED_CANCODER) {
            return FeedbackSensorSourceValue.RemoteCANcoder;
        }
        if (RobotBase.isSimulation() || PhoenixUtil.isProLicensed(turn)) {
            return FeedbackSensorSourceValue.FusedCANcoder;
        }
        PhoenixUtil.licenseAlert("PHOENIX_PRO is true but swerve steer TalonFX " + turn.getDeviceID()
            + " reports no Pro license, so its CANcoder runs as a remote sensor instead of fused. License it or "
            + "set Constants.Hardware.PHOENIX_PRO to false.");
        return FeedbackSensorSourceValue.RemoteCANcoder;
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // One quiet try every 2 s while disabled: a device that was powered late is
        // set up without a code restart.
        if (!problem.isEmpty() && DriverStation.isDisabled() && Timer.getTimestamp() >= nextTry) {
            problem = writeSettings(1);
            nextTry = Timer.getTimestamp() + 2.0;
        }
        inputs.problem = problem;
        inputs.driveConnected = BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveAppliedVolts, driveCurrent).isOK();
        inputs.driveRestarted = PhoenixUtil.restarted(driveTalon);
        inputs.drivePositionRad = drivePosition.getValueAsDouble() * 2.0 * Math.PI;
        inputs.driveVelocityRadPerSec = driveVelocity.getValueAsDouble() * 2.0 * Math.PI;
        inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
        inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

        inputs.turnConnected = BaseStatusSignal.refreshAll(turnPosition, turnVelocity, turnAppliedVolts, turnCurrent).isOK();
        inputs.turnEncoderConnected = BaseStatusSignal.refreshAll(turnAbsolutePosition).isOK();
        inputs.turnAbsolutePosition = Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
        inputs.turnPosition = Rotation2d.fromRotations(turnPosition.getValueAsDouble());
        inputs.turnVelocityRadPerSec = turnVelocity.getValueAsDouble() * 2.0 * Math.PI;
        inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
        inputs.turnCurrentAmps = turnCurrent.getValueAsDouble();
        // The rotor, not the CANcoder-fed position above: the calibration
        // routine compares the motor's own direction with the encoder's.
        BaseStatusSignal.refreshAll(turnRotorPosition);
        inputs.turnMotorPositionRad = turnRotorPosition.getValueAsDouble() * 2.0 * Math.PI / Resolved.Swerve.turnGearRatio();

        // Drain the high-frequency odometry samples collected since last loop.
        inputs.odometryTimestamps = timestampQueue.stream().mapToDouble(Double::doubleValue).toArray();
        inputs.odometryDrivePositionsRad = drivePositionQueue.stream().mapToDouble(v -> v * 2.0 * Math.PI).toArray();
        inputs.odometryTurnPositions = turnPositionQueue.stream().map(Rotation2d::fromRotations).toArray(Rotation2d[]::new);
        timestampQueue.clear();
        drivePositionQueue.clear();
        turnPositionQueue.clear();
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
        driveTalon.setControl(driveVelocityRequest
            .withVelocity(velocityRadPerSec / (2.0 * Math.PI))
            .withFeedForward(feedforwardVolts));
    }

    @Override public void setDriveOpenLoop(double volts) { driveTalon.setControl(driveVoltageRequest.withOutput(volts)); }
    @Override public void setTurnPosition(Rotation2d rotation) { turnTalon.setControl(turnPositionRequest.withPosition(rotation.getRotations())); }
    @Override public void setTurnOpenLoop(double volts) { turnTalon.setControl(turnVoltageRequest.withOutput(volts)); }

    @Override
    public void setDriveBrakeMode(boolean enable) {
        driveConfig.MotorOutput.NeutralMode = enable ? NeutralModeValue.Brake : NeutralModeValue.Coast;
        driveTalon.getConfigurator().apply(driveConfig.MotorOutput);
    }

    @Override
    public void setTurnBrakeMode(boolean enable) {
        turnConfig.MotorOutput.NeutralMode = enable ? NeutralModeValue.Brake : NeutralModeValue.Coast;
        turnTalon.getConfigurator().apply(turnConfig.MotorOutput);
    }

    @Override
    public void setDriveGains(double kS, double kV, double kA, double kP) {
        // Same 2*PI rad/rot conversion as the constructor, and for the same
        // reason: the constants are per wheel RADIAN, this loop runs in wheel
        // ROTATIONS. Getting this wrong is the rotor-vs-wheel gain trap
        // SwerveUnitTest exists to catch, so it is written once, here.
        driveConfig.Slot0.kS = kS;
        driveConfig.Slot0.kV = kV * 2.0 * Math.PI;
        driveConfig.Slot0.kA = kA * 2.0 * Math.PI;
        driveConfig.Slot0.kP = kP * 2.0 * Math.PI;
        driveTalon.getConfigurator().apply(driveConfig.Slot0);
    }

    @Override
    public void setTurnGains(double kP, double kD) {
        turnConfig.Slot0.kP = kP * 2.0 * Math.PI; // V/rad -> V/rot
        turnConfig.Slot0.kD = kD * 2.0 * Math.PI;
        turnTalon.getConfigurator().apply(turnConfig.Slot0);
    }

    @Override
    public void setDriveCurrentLimit(double amps) {
        // Stator only, matching the constructor: on a Kraken that is the limit
        // that binds when a module is pushed into a stall, and it is the number
        // PathPlanner sizes its acceleration limits from.
        driveConfig.CurrentLimits.StatorCurrentLimit = amps;
        driveTalon.getConfigurator().apply(driveConfig.CurrentLimits);
    }

    @Override
    public void setTurnCurrentLimit(double amps) {
        turnConfig.CurrentLimits.StatorCurrentLimit = amps;
        turnTalon.getConfigurator().apply(turnConfig.CurrentLimits);
    }

    @Override
    public void setCalibration(double encoderOffsetRotations, boolean driveInverted, boolean turnInverted) {
        cancoderConfig.MagnetSensor.MagnetOffset = encoderOffsetRotations;
        driveConfig.MotorOutput.Inverted = inverted(driveInverted);
        turnConfig.MotorOutput.Inverted = inverted(turnInverted);
        problem = writeSettings(5);
    }

    static InvertedValue inverted(boolean inverted) {
        return inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    }
}
