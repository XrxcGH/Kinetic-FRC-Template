package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.hardware.Resolved;
import frc.robot.hardware.SwerveCalibration;

/**
 * NEO (Spark MAX) swerve module: drive in closed-loop velocity, steer in
 * closed-loop position with wrapping. The Spark MAX can't fuse a CTRE CANcoder,
 * so the steer relative encoder is SEEDED from the CANcoder's absolute reading at
 * boot. Selected on the real robot when {@link frc.robot.Constants.Hardware#DRIVE_MOTOR}
 * is a SPARK MAX motor. Uses the SAME per-module CAN IDs + CANcoder offsets as the Kraken version,
 * so switching motor type needs no other changes (the inversions are measured
 * again after a TalonFX-to-SPARK swap; see {@link SwerveCalibration}).
 *
 * <p>The encoder offset and the two inversions come from
 * {@link SwerveCalibration}: typed, measured, or missing. A missing value is
 * written as 0 or not inverted, and the module is refused by {@code Swerve}
 * until it is measured, so that value never steers or drives it.
 */
public class ModuleIONeo implements ModuleIO {

    private final SparkMax driveMotor;
    private final SparkMax turnMotor;
    private final RelativeEncoder driveEncoder;
    private final RelativeEncoder turnEncoder;
    private final SparkClosedLoopController driveController;
    private final SparkClosedLoopController turnController;
    private final CANcoder cancoder;
    private final CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();
    private final int cancoderId;

    // The drive feedforward is applied per-call in volts rather than configured
    // on the controller, so live gains have to live here for setDriveVelocity to
    // see them. They start at the deployed constants, exactly like the
    // controller-side gains do.
    private double driveKS = SwerveConstants.DRIVE_kS;
    private double driveKV = Resolved.Swerve.driveKv();

    public ModuleIONeo(ModuleConfig cfg, SwerveCalibration.Applied cal) {
        driveMotor = new SparkMax(cfg.driveId(), MotorType.kBrushless);
        turnMotor = new SparkMax(cfg.turnId(), MotorType.kBrushless);
        cancoder = new CANcoder(cfg.cancoderId(), SwerveConstants.CAN_BUS_HANDLE);
        cancoderId = cfg.cancoderId();

        cancoderConfig.MagnetSensor.MagnetOffset = cal.deviceOffset();
        cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        cancoder.getConfigurator().apply(cancoderConfig);

        // Drive: encoder scaled to WHEEL radians / rad-per-sec.
        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig
            .inverted(cal.deviceDriveInverted())
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Swerve.driveCurrentLimit())) // NEO-sized, not the Kraken stator figure
            .voltageCompensation(12.0);
        driveConfig.encoder
            .positionConversionFactor(2.0 * Math.PI / Resolved.Swerve.driveGearRatio())
            .velocityConversionFactor(2.0 * Math.PI / Resolved.Swerve.driveGearRatio() / 60.0);
        // Constants are VOLTS per wheel rad/s; the REV loop outputs DUTY CYCLE with
        // 12 V compensation, so divide by 12. (kS/kV feedforward is applied per-call
        // in volts - no conversion needed there.)
        driveConfig.closedLoop.p(SwerveConstants.DRIVE_kP / 12.0);
        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Steer: encoder scaled to WHEEL radians; position wrapping over [-pi, pi].
        SparkMaxConfig turnConfig = new SparkMaxConfig();
        turnConfig
            .inverted(cal.deviceTurnInverted())
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Swerve.steerCurrentLimit()))
            .voltageCompensation(12.0);
        turnConfig.encoder
            .positionConversionFactor(2.0 * Math.PI / Resolved.Swerve.turnGearRatio())
            .velocityConversionFactor(2.0 * Math.PI / Resolved.Swerve.turnGearRatio() / 60.0);
        turnConfig.closedLoop
            // V per wheel radian -> voltage-compensated duty cycle per radian.
            // NOTE: kP converts exactly; kD's derivative TIME BASE differs between
            // the two controllers, so verify damping on the robot and retune kD.
            .p(SwerveConstants.TURN_kP / 12.0).d(SwerveConstants.TURN_kD / 12.0)
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(-Math.PI, Math.PI);
        turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        driveEncoder = driveMotor.getEncoder();
        turnEncoder = turnMotor.getEncoder();
        driveController = driveMotor.getClosedLoopController();
        turnController = turnMotor.getClosedLoopController();

        driveEncoder.setPosition(0);
        seedSteerEncoder(1.0);
    }

    /**
     * Seed the steer relative encoder from the CANcoder's absolute angle -
     * WAITING for a real frame first. Reading immediately after boot can return
     * a silent 0 before any CAN frame has arrived, which would seed every steer
     * angle wrong with no message.
     */
    private void seedSteerEncoder(double timeoutSeconds) {
        var absolutePosition = cancoder.getAbsolutePosition();
        absolutePosition.waitForUpdate(timeoutSeconds);
        if (absolutePosition.getStatus().isOK()) {
            turnEncoder.setPosition(absolutePosition.getValueAsDouble() * 2.0 * Math.PI);
        } else {
            edu.wpi.first.wpilibj.DriverStation.reportError(
                "[Swerve] CANcoder " + cancoderId + " did not respond - steer angle NOT seeded!", false);
        }
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // A disconnected Spark reads ~0 V bus voltage (REV has no cheap explicit
        // "connected" signal) - hardcoding true would dead-wire the module-health
        // alert and the Driver/Ready check for NEO drivetrains.
        inputs.driveConnected = driveMotor.getBusVoltage() > 4.0;
        inputs.drivePositionRad = driveEncoder.getPosition();
        inputs.driveVelocityRadPerSec = driveEncoder.getVelocity();
        inputs.driveAppliedVolts = driveMotor.getAppliedOutput() * driveMotor.getBusVoltage();
        inputs.driveCurrentAmps = driveMotor.getOutputCurrent();

        inputs.turnConnected = turnMotor.getBusVoltage() > 4.0;
        inputs.turnEncoderConnected = cancoder.isConnected();
        inputs.turnAbsolutePosition = Rotation2d.fromRotations(cancoder.getAbsolutePosition().getValueAsDouble());
        // The steer relative encoder is the motor's own sensor, so it is also the
        // reading the calibration routine compares with the CANcoder.
        inputs.turnMotorPositionRad = turnEncoder.getPosition();
        inputs.turnPosition = Rotation2d.fromRadians(inputs.turnMotorPositionRad);
        inputs.turnVelocityRadPerSec = turnEncoder.getVelocity();
        inputs.turnAppliedVolts = turnMotor.getAppliedOutput() * turnMotor.getBusVoltage();
        inputs.turnCurrentAmps = turnMotor.getOutputCurrent();

        // Spark MAX has no high-frequency signal thread; provide one sample per loop.
        inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
        inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
        inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
        double ff = driveKS * Math.signum(velocityRadPerSec)
            + driveKV * velocityRadPerSec
            + feedforwardVolts;
        driveController.setSetpoint(velocityRadPerSec, ControlType.kVelocity, ClosedLoopSlot.kSlot0, ff, ArbFFUnits.kVoltage);
    }

    @Override public void setDriveOpenLoop(double volts) { driveMotor.setVoltage(volts); }
    @Override public void setTurnPosition(Rotation2d rotation) { turnController.setSetpoint(rotation.getRadians(), ControlType.kPosition); }
    @Override public void setTurnOpenLoop(double volts) { turnMotor.setVoltage(volts); }

    @Override
    public void setDriveBrakeMode(boolean enable) {
        driveMotor.configure(new SparkMaxConfig().idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast),
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setTurnBrakeMode(boolean enable) {
        turnMotor.configure(new SparkMaxConfig().idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast),
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setDriveGains(double kS, double kV, double kA, double kP) {
        // kA is accepted and not used: the REV loop takes no acceleration
        // feedforward term, so a Kraken robot honors it and a NEO robot does not.
        // Saying so here beats silently pretending the number did something.
        driveKS = kS;
        driveKV = kV;
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.p(kP / 12.0); // V per wheel rad/s -> compensated duty cycle
        driveMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setTurnGains(double kP, double kD) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.p(kP / 12.0).d(kD / 12.0);
        turnMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setDriveCurrentLimit(double amps) {
        // A Spark MAX has one smart current limit and it already acts on motor
        // current, so this single number does the job the Kraken needs a stator
        // limit for. The knob's DEFAULT is the NEO-sized figure, not the Kraken
        // stator one - see SwerveConstants.DRIVE_CURRENT_LIMIT.
        driveMotor.configure(new SparkMaxConfig().smartCurrentLimit((int) Math.round(amps)),
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setTurnCurrentLimit(double amps) {
        turnMotor.configure(new SparkMaxConfig().smartCurrentLimit((int) Math.round(amps)),
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setCalibration(double encoderOffsetRotations, boolean driveInverted, boolean turnInverted) {
        cancoderConfig.MagnetSensor.MagnetOffset = encoderOffsetRotations;
        cancoder.getConfigurator().apply(cancoderConfig.MagnetSensor);
        driveMotor.configure(new SparkMaxConfig().inverted(driveInverted),
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        turnMotor.configure(new SparkMaxConfig().inverted(turnInverted),
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        // The steer relative encoder was seeded through the old offset (and may
        // now count the other way), so seed it again.
        seedSteerEncoder(0.5);
    }
}
