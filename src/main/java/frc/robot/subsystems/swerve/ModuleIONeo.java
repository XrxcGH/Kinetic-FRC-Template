package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.REVLibError;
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

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.hardware.Resolved;
import frc.robot.hardware.SwerveCalibration;
import frc.robot.util.PhoenixUtil;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) swerve module: drive in closed-loop velocity, steer in
 * closed-loop position with wrapping. The Spark MAX can't fuse a CTRE CANcoder,
 * so the steer relative encoder is SEEDED from the CANcoder's absolute reading at
 * boot, and again while disabled if the two disagree. Until that has worked the
 * module reports a problem and Swerve refuses to drive. Selected on the real robot when {@link frc.robot.Constants.Hardware#DRIVE_MOTOR}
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
    private final SparkMaxConfig driveConfig = new SparkMaxConfig();
    private final SparkMaxConfig turnConfig = new SparkMaxConfig();

    // Which device did not take its settings, or "", and when to try again.
    private String settingsProblem;
    private double nextTry = 0.0;
    // False until the steer encoder has been set from the CANcoder.
    private boolean seeded = false;
    // After a restart of the steer SPARK: true until it knows its angle again.
    private boolean steerLost = false;
    private boolean seedSent = false;
    // The calibration routine compares the two sensors, so leave them alone.
    private boolean measuring = false;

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

        // Drive: encoder scaled to WHEEL radians / rad-per-sec.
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

        // Steer: encoder scaled to WHEEL radians; position wrapping over [-pi, pi].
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
        settingsProblem = writeSettings(5);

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
        seeded = absolutePosition.getStatus().isOK()
            && turnEncoder.setPosition(absolutePosition.getValueAsDouble() * 2.0 * Math.PI) == REVLibError.kOk;
        if (!seeded) {
            DriverStation.reportError("[Swerve] CANcoder " + cancoderId
                + " did not respond, so the steering angle is not known. The robot will not drive until it does.", false);
        }
    }

    /**
     * True when the steer encoder must be set from the CANcoder (both in
     * radians): it never was, or the two disagree by more than 5 degrees, which
     * is what a SPARK that lost power for a moment looks like. A turning wheel is
     * left alone, because the two readings are not from the same instant. After a
     * restart that the SPARK reported it is told until {@link #seedArrived}.
     */
    static boolean needsSeed(boolean seeded, boolean restarted, double absoluteRad, double motorRad,
            double velocityRadPerSec) {
        return !seeded || restarted || Math.abs(velocityRadPerSec) < 0.1
            && Math.abs(MathUtil.angleModulus(absoluteRad - motorRad)) > Math.toRadians(5.0);
    }

    /** True when the angle that was sent has arrived: both sensors say the same again. */
    static boolean seedArrived(boolean sent, double absoluteRad, double motorRad) {
        return sent && Math.abs(MathUtil.angleModulus(absoluteRad - motorRad)) <= Math.toRadians(5.0);
    }

    /**
     * A SPARK that loses power in a match forgets the live gains, and the steer SPARK
     * also the wheel's angle. The CANcoder still knows it, so tell the SPARK at once,
     * also while enabled. Until it has arrived, this module gets no power.
     */
    private void repairAfterRestart(boolean driveRestarted, boolean turnRestarted) {
        if (driveRestarted) {
            driveMotor.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        }
        if (turnRestarted) {
            turnMotor.configure(turnConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
            steerLost = true;
            seedSent = false;
            DriverStation.reportWarning("[Swerve] Steer SPARK " + turnMotor.getDeviceId() + " restarted. Its module gets "
                + "no power until it knows its angle again. Check its power wires.", false);
        }
        var absolutePosition = cancoder.getAbsolutePosition();
        if (!steerLost || measuring || !absolutePosition.getStatus().isOK()) {
            return;
        }
        double absolute = absolutePosition.getValueAsDouble() * 2.0 * Math.PI;
        if (seedArrived(seedSent, absolute, turnEncoder.getPosition())) {
            steerLost = false;
            seeded = true;
        } else if (needsSeed(seeded, steerLost, absolute, turnEncoder.getPosition(), turnEncoder.getVelocity())) {
            seedSent = turnEncoder.setPosition(absolute) == REVLibError.kOk;
        }
    }

    /** While disabled: finish what boot could not do. */
    private void repairWhileDisabled() {
        if (!DriverStation.isDisabled()) {
            return;
        }
        if (!settingsProblem.isEmpty() && Timer.getTimestamp() >= nextTry) {
            settingsProblem = writeSettings(1);
            nextTry = Timer.getTimestamp() + 2.0;
        }
        var absolutePosition = cancoder.getAbsolutePosition();
        if (!measuring && absolutePosition.getStatus().isOK()) {
            double absolute = absolutePosition.getValueAsDouble() * 2.0 * Math.PI;
            if (!steerLost && needsSeed(seeded, false, absolute, turnEncoder.getPosition(), turnEncoder.getVelocity())) {
                seeded = turnEncoder.setPosition(absolute) == REVLibError.kOk;
            }
        }
    }

    /**
     * Writes every setting into the three devices, and says which device did not
     * take them. A module with a wrong offset, direction, or gear ratio must not
     * drive, so Swerve refuses until this has worked.
     */
    private String writeSettings(int attempts) {
        if (!PhoenixUtil.tryUntilOk(attempts, () -> cancoder.getConfigurator().apply(cancoderConfig))) {
            return "CANcoder " + cancoderId + " did not take its settings (the encoder offset)";
        }
        if (!SparkUtil.tryUntilOk(attempts, () -> driveMotor.configure(driveConfig,
                ResetMode.kResetSafeParameters, PersistMode.kPersistParameters))) {
            return "drive SPARK " + driveMotor.getDeviceId() + " did not take its settings (direction, gear ratio, "
                + "and current limit)";
        }
        if (!SparkUtil.tryUntilOk(attempts, () -> turnMotor.configure(turnConfig,
                ResetMode.kResetSafeParameters, PersistMode.kPersistParameters))) {
            return "steer SPARK " + turnMotor.getDeviceId() + " did not take its settings (direction, gear ratio, "
                + "and current limit)";
        }
        return "";
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        inputs.driveRestarted = SparkUtil.restarted(driveMotor);
        repairAfterRestart(inputs.driveRestarted, SparkUtil.restarted(turnMotor));
        repairWhileDisabled();
        if (!settingsProblem.isEmpty()) {
            inputs.problem = settingsProblem;
        } else if (!seeded && !measuring) {
            inputs.problem = "the steering angle is not known, because CANcoder " + cancoderId + " has not answered";
        } else {
            inputs.problem = "";
        }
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
        inputs.turnPosition = steerLost ? inputs.turnAbsolutePosition
            : Rotation2d.fromRadians(inputs.turnMotorPositionRad);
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
        if (steerLost) {
            driveMotor.setVoltage(0.0);
            return;
        }
        double ff = driveKS * Math.signum(velocityRadPerSec)
            + driveKV * velocityRadPerSec
            + feedforwardVolts;
        driveController.setSetpoint(velocityRadPerSec, ControlType.kVelocity, ClosedLoopSlot.kSlot0, ff, ArbFFUnits.kVoltage);
    }

    @Override public void setDriveOpenLoop(double volts) { driveMotor.setVoltage(steerLost ? 0.0 : volts); }
    @Override public void setTurnOpenLoop(double volts) { turnMotor.setVoltage(steerLost ? 0.0 : volts); }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        if (steerLost) {
            turnMotor.setVoltage(0.0);
        } else {
            turnController.setSetpoint(rotation.getRadians(), ControlType.kPosition);
        }
    }

    @Override
    public void setDriveBrakeMode(boolean enable) {
        driveConfig.idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast);
        driveMotor.configure(driveConfig,
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setTurnBrakeMode(boolean enable) {
        turnConfig.idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast);
        turnMotor.configure(turnConfig,
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setDriveGains(double kS, double kV, double kA, double kP) {
        // kA is accepted and not used: the REV loop takes no acceleration
        // feedforward term, so a Kraken robot honors it and a NEO robot does not.
        // Saying so here beats silently pretending the number did something.
        driveKS = kS;
        driveKV = kV;
        // Into driveConfig, which writeSettings writes whole after a calibration.
        driveConfig.closedLoop.p(kP / 12.0); // V per wheel rad/s -> compensated duty cycle
        driveMotor.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setTurnGains(double kP, double kD) {
        turnConfig.closedLoop.p(kP / 12.0).d(kD / 12.0);
        turnMotor.configure(turnConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setDriveCurrentLimit(double amps) {
        // A Spark MAX has one smart current limit and it already acts on motor
        // current, so this single number does the job the Kraken needs a stator
        // limit for. The knob's DEFAULT is the NEO-sized figure, not the Kraken
        // stator one - see SwerveConstants.DRIVE_CURRENT_LIMIT.
        driveConfig.smartCurrentLimit((int) Math.round(amps));
        driveMotor.configure(driveConfig,
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setTurnCurrentLimit(double amps) {
        turnConfig.smartCurrentLimit((int) Math.round(amps));
        turnMotor.configure(turnConfig,
            ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setCalibration(double encoderOffsetRotations, boolean driveInverted, boolean turnInverted) {
        cancoderConfig.MagnetSensor.MagnetOffset = encoderOffsetRotations;
        driveConfig.inverted(driveInverted);
        turnConfig.inverted(turnInverted);
        settingsProblem = writeSettings(5);
        // The steer relative encoder was seeded through the old offset (and may
        // now count the other way), so seed it again.
        seedSteerEncoder(0.5);
    }

    @Override
    public void setMeasuring(boolean measuring) { this.measuring = measuring; }
}
