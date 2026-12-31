package frc.robot.subsystems.climber;

import com.revrobotics.REVLibError;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

import frc.robot.Constants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Climber} hardware: closed-loop position
 * in MECHANISM ROTATIONS, brake mode, soft limits. Selected when
 * {@link ClimberConstants#MOTOR} is NEO.
 *
 * Gains in {@link ClimberConstants} are PHOENIX units (volts per mechanism
 * rotation); both vendors run this loop in mechanism rotations, so only the
 * output base differs (/12 V). Simulation mirrors ClimberIOTalonFX.
 */
public class ClimberIONeo implements ClimberIO {

    private static final double MECH_ROT_PER_MOTOR_ROTATION = 1.0 / ClimberConstants.GEAR_RATIO;
    /** Phoenix volts-per-rotation -> REV duty-cycle-per-rotation. */
    private static final double GAIN_SCALE = 1.0 / 12.0;

    private final SparkMax motor = new SparkMax(ClimberConstants.MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;
    private final DCMotorSim sim;
    private final SparkMaxSim sparkSim;

    public ClimberIONeo() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(ClimberConstants.INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Climber.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        config.signals.warningsPeriodMs(SparkUtil.RESTART_REPORT_MS).primaryEncoderPositionAlwaysOn(true);
        config.encoder
            .positionConversionFactor(MECH_ROT_PER_MOTOR_ROTATION)
            .velocityConversionFactor(MECH_ROT_PER_MOTOR_ROTATION / 60.0);
        applyGains(config, ClimberConstants.kP, ClimberConstants.kI, ClimberConstants.kD);
        config.softLimit
            .forwardSoftLimit(ClimberConstants.MAX_POSITION).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(ClimberConstants.MIN_POSITION).reverseSoftLimitEnabled(true);
        BootSeed.askIfTurnedOn(NAME, motor); // before configure()
        SparkUtil.tryUntilOk(5, "Climber motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        encoder = motor.getEncoder();
        controller = motor.getClosedLoopController();
        // A Spark MAX keeps its encoder position across a code redeploy - see
        // BootSeed. Zeroing a partly extended winch moves both soft limits.
        BootSeed.Zero zero = BootSeed.spark(NAME, motor.getDeviceId(), ClimberConstants.INVERTED,
            0.0, MECH_ROT_PER_MOTOR_ROTATION, Constants.REDEPLOY_DETECT_ROTATIONS, "rot");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor, encoder))
                && BootSeed.writeStart(NAME, () -> encoder.setPosition(0) == REVLibError.kOk)) {
            System.out.println("[Climber] Boot: encoder zeroed - the climber must be fully retracted.");
        }

        boolean simulation = RobotBase.isSimulation();
        sim = simulation
            ? new DCMotorSim(
                LinearSystemId.createDCMotorSystem(Resolved.Climber.dcMotor(), 0.05, ClimberConstants.GEAR_RATIO),
                Resolved.Climber.dcMotor())
            : null;
        sparkSim = simulation ? new SparkMaxSim(motor, Resolved.Climber.dcMotor()) : null;
    }

    private static void applyGains(SparkMaxConfig config, double kP, double kI, double kD) {
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
    }

    @Override
    public void updateInputs(ClimberIOInputs inputs) {
        if (sim != null) {
            sim.setInputVoltage(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            // iterate() wants velocity in the encoder's CONVERTED units (mech rot/s).
            sparkSim.iterate(Units.radiansToRotations(sim.getAngularVelocityRadPerSec()),
                RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
        }
        inputs.connected = sim != null || motor.getBusVoltage() > 4.0;
        inputs.restarted = SparkUtil.restarted(motor);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        inputs.positionRotations = encoder.getPosition();
        inputs.velocityRps = encoder.getVelocity();
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.supplyCurrentAmps = motor.getOutputCurrent();
        inputs.temperatureCelsius = motor.getMotorTemperature();
    }

    @Override public void setPosition(double rotations) { controller.setSetpoint(rotations, ControlType.kPosition); }
    @Override public void setDutyCycle(double output) { motor.set(output); }
    @Override public void setNeutral() { motor.set(0); }

    @Override
    public void setGains(double kP, double kI, double kD) {
        SparkMaxConfig config = new SparkMaxConfig();
        applyGains(config, kP, kI, kD);
        SparkUtil.tryUntilOk(3, "Climber motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        // ONE limit on a SPARK: the smart limit, which acts on motor current.
        // It comes from the SUPPLY field, as in the constructor, because that is
        // the value the boot check holds to the motor's ceiling (a NEO 550's
        // 30 A). The stator value is for the TalonFX IOs and is not applied here.
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit((int) Math.round(supplyAmps));
        SparkUtil.tryUntilOk(3, "Climber motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setSoftLimits(double minRotations, double maxRotations) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.softLimit
            .forwardSoftLimit(maxRotations).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(minRotations).reverseSoftLimitEnabled(true);
        SparkUtil.tryUntilOk(3, "Climber motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }
}
