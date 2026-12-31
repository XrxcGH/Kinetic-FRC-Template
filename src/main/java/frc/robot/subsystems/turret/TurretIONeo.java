package frc.robot.subsystems.turret;

import com.revrobotics.REVLibError;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

import frc.robot.Constants;
import frc.robot.Constants.TurretConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Turret} hardware: closed-loop position
 * in degrees with soft limits. Selected when {@link TurretConstants#MOTOR}
 * is NEO.
 *
 * Gains in {@link TurretConstants} are PHOENIX units (volts per mechanism
 * rotation), converted at this seam (/360 deg, /12 V). The chassis-omega
 * counter-rotation feedforward is honored here too (kV * velocity, applied as
 * arbitrary FF volts) - vendor parity with TurretIOTalonFX, not a silent drop.
 * Simulation mirrors TurretIOTalonFX via {@link SparkMaxSim}.
 */
public class TurretIONeo implements TurretIO {

    private static final double DEGREES_PER_MOTOR_ROTATION = 360.0 / TurretConstants.GEAR_RATIO;
    private static final double GAIN_SCALE = 1.0 / 360.0 / 12.0;

    private final SparkMax motor = new SparkMax(TurretConstants.MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;
    private final DCMotorSim sim;
    private final SparkMaxSim sparkSim;

    private double kVVoltsPerRps = Resolved.Turret.kV();
    private double kSVolts = TurretConstants.kS;

    public TurretIONeo() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(TurretConstants.INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Turret.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        config.signals.warningsPeriodMs(SparkUtil.RESTART_REPORT_MS).primaryEncoderPositionAlwaysOn(true);
        config.encoder
            .positionConversionFactor(DEGREES_PER_MOTOR_ROTATION)
            .velocityConversionFactor(DEGREES_PER_MOTOR_ROTATION / 60.0);
        applyGains(config, TurretConstants.kP, TurretConstants.kI, TurretConstants.kD);
        config.softLimit
            .forwardSoftLimit(TurretConstants.MAX_ANGLE).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(TurretConstants.MIN_ANGLE).reverseSoftLimitEnabled(true);
        BootSeed.askIfTurnedOn(NAME, motor); // before configure()
        SparkUtil.tryUntilOk(5, "Turret motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        encoder = motor.getEncoder();
        controller = motor.getClosedLoopController();
        // A Spark MAX keeps its encoder position across a code redeploy, so
        // redeploying while aimed sideways would call that direction "straight
        // ahead" for the rest of the power cycle. See BootSeed.
        BootSeed.Zero zero = BootSeed.spark(NAME, motor.getDeviceId(), TurretConstants.INVERTED,
            0.0, DEGREES_PER_MOTOR_ROTATION, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor, encoder))
                && BootSeed.writeStart(NAME, () -> encoder.setPosition(0) == REVLibError.kOk)) {
            System.out.println("[Turret] Boot: encoder seeded to 0 deg - the turret must be pointing straight ahead.");
        }

        boolean simulation = RobotBase.isSimulation();
        sim = simulation
            ? new DCMotorSim(
                LinearSystemId.createDCMotorSystem(
                    Resolved.Turret.dcMotor(), TurretConstants.SIM_MOI_KG_M2, TurretConstants.GEAR_RATIO),
                Resolved.Turret.dcMotor())
            : null;
        sparkSim = simulation ? new SparkMaxSim(motor, Resolved.Turret.dcMotor()) : null;
    }

    private static void applyGains(SparkMaxConfig config, double kP, double kI, double kD) {
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        if (sim != null) {
            sim.setInputVoltage(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            sparkSim.iterate(Math.toDegrees(sim.getAngularVelocityRadPerSec()),
                RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
        }
        inputs.connected = sim != null || motor.getBusVoltage() > 4.0;
        inputs.restarted = SparkUtil.restarted(motor);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        inputs.positionDeg = encoder.getPosition();
        inputs.velocityDegPerSec = encoder.getVelocity();
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.supplyCurrentAmps = motor.getOutputCurrent();
        inputs.temperatureCelsius = motor.getMotorTemperature();
    }

    @Override
    public void setAngle(double degrees, double velocityRps) {
        // Chassis-omega counter-rotation FF in volts (kV is V per mechanism
        // rot/s) - keeps the turret field-locked while the chassis spins, same
        // as the Kraken path.
        double ffVolts = kSVolts * TurretIO.frictionShare(velocityRps) + kVVoltsPerRps * velocityRps;
        controller.setSetpoint(degrees, ControlType.kPosition,
            ClosedLoopSlot.kSlot0, ffVolts, ArbFFUnits.kVoltage);
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV) {
        kSVolts = kS;
        kVVoltsPerRps = kV;
        SparkMaxConfig config = new SparkMaxConfig();
        applyGains(config, kP, kI, kD);
        SparkUtil.tryUntilOk(3, "Turret motor " + motor.getDeviceId(), () ->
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
        SparkUtil.tryUntilOk(3, "Turret motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setSoftLimits(double minDegrees, double maxDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.softLimit
            .forwardSoftLimit(maxDegrees).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(minDegrees).reverseSoftLimitEnabled(true);
        SparkUtil.tryUntilOk(3, "Turret motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override public void setDutyCycle(double output) { motor.set(output); }
    @Override public void setNeutral() { motor.set(0); }
}
