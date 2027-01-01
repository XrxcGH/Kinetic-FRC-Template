package frc.robot.subsystems.shooter;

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

import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Shooter} hardware: two NEOs in
 * closed-loop velocity (wheel rotations/sec) with a per-call kS/kV arbitrary FF
 * in volts. Selected when {@link ShooterConstants#MOTOR} is NEO.
 *
 * GAIN UNITS: both vendors run this loop in wheel rot/s, so only the output
 * base differs - Phoenix kP is volts per rot/s of error, REV is duty cycle per
 * rot/s: divide by 12 V. The arbitrary FF is already volts (no conversion).
 * Simulation mirrors ShooterIOTalonFX with two {@link FlywheelSim} plants.
 */
public class ShooterIONeo implements ShooterIO {

    // Motor RPM -> wheel rotations/sec.
    private static final double WHEEL_RPS_PER_MOTOR_RPM = 1.0 / ShooterConstants.GEAR_RATIO / 60.0;
    /** Phoenix volts-per-rps -> REV duty-cycle-per-rps. */
    private static final double GAIN_SCALE = 1.0 / 12.0;

    private final SparkMax top = new SparkMax(ShooterConstants.TOP_ID, MotorType.kBrushless);
    private final SparkMax bottom = new SparkMax(ShooterConstants.BOTTOM_ID, MotorType.kBrushless);
    private final RelativeEncoder topEncoder;
    private final RelativeEncoder bottomEncoder;
    private final SparkClosedLoopController topController;
    private final SparkClosedLoopController bottomController;
    private final FlywheelSim topSim;
    private final FlywheelSim bottomSim;
    private final SparkMaxSim topSparkSim;
    private final SparkMaxSim bottomSparkSim;

    private double kSVolts = ShooterConstants.kS;
    private double kVVoltsPerRps = Resolved.Shooter.kV();

    public ShooterIONeo() {
        configure(top, ShooterConstants.TOP_INVERTED);
        configure(bottom, ShooterConstants.BOTTOM_INVERTED);
        topEncoder = top.getEncoder();
        bottomEncoder = bottom.getEncoder();
        topController = top.getClosedLoopController();
        bottomController = bottom.getClosedLoopController();

        boolean simulation = RobotBase.isSimulation();
        topSim = simulation ? makeSim() : null;
        bottomSim = simulation ? makeSim() : null;
        topSparkSim = simulation ? new SparkMaxSim(top, Resolved.Shooter.dcMotor()) : null;
        bottomSparkSim = simulation ? new SparkMaxSim(bottom, Resolved.Shooter.dcMotor()) : null;
    }

    private static FlywheelSim makeSim() {
        return new FlywheelSim(
            LinearSystemId.createFlywheelSystem(Resolved.Shooter.dcMotor(), ShooterConstants.SIM_MOI_KG_M2, ShooterConstants.GEAR_RATIO),
            Resolved.Shooter.dcMotor());
    }

    private void configure(SparkMax motor, boolean inverted) {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(inverted)
            .idleMode(IdleMode.kCoast) // let flywheels spin down freely
            .smartCurrentLimit((int) Math.round(Resolved.Shooter.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        config.encoder
            .positionConversionFactor(1.0 / ShooterConstants.GEAR_RATIO)
            .velocityConversionFactor(WHEEL_RPS_PER_MOTOR_RPM)
            .uvwMeasurementPeriod(10).uvwAverageDepth(2); // REV's defaults (32 ms, 8) make the speed about 0.1 s old
        applyGains(config, ShooterConstants.kP, ShooterConstants.kI, ShooterConstants.kD);
        SparkUtil.tryUntilOk(5, "Shooter motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    }

    private static void applyGains(SparkMaxConfig config, double kP, double kI, double kD) {
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        if (topSim != null) {
            advanceSim(topSim, topSparkSim);
            advanceSim(bottomSim, bottomSparkSim);
        }
        inputs.topConnected = topSim != null || top.getBusVoltage() > 4.0;
        inputs.bottomConnected = topSim != null || bottom.getBusVoltage() > 4.0;
        inputs.restarted = SparkUtil.restarted(top) | SparkUtil.restarted(bottom);
        inputs.topRps = topEncoder.getVelocity();
        inputs.bottomRps = bottomEncoder.getVelocity();
        inputs.topAppliedVolts = top.getAppliedOutput() * top.getBusVoltage();
        inputs.bottomAppliedVolts = bottom.getAppliedOutput() * bottom.getBusVoltage();
        inputs.topSupplyCurrentAmps = top.getOutputCurrent();
        inputs.bottomSupplyCurrentAmps = bottom.getOutputCurrent();
    }

    private static void advanceSim(FlywheelSim flywheelSim, SparkMaxSim sparkSim) {
        flywheelSim.setInputVoltage(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
        flywheelSim.update(Constants.LOOP_PERIOD_SECS);
        // iterate() wants velocity in the encoder's CONVERTED units (wheel rot/s).
        sparkSim.iterate(Units.radiansToRotations(flywheelSim.getAngularVelocityRadPerSec()),
            RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
    }

    @Override
    public void setVelocity(double topRps, double bottomRps) {
        topController.setSetpoint(topRps, ControlType.kVelocity, ClosedLoopSlot.kSlot0, ff(topRps), ArbFFUnits.kVoltage);
        bottomController.setSetpoint(bottomRps, ControlType.kVelocity, ClosedLoopSlot.kSlot0, ff(bottomRps), ArbFFUnits.kVoltage);
    }

    private double ff(double rps) {
        return kSVolts * Math.signum(rps) + kVVoltsPerRps * rps;
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV) {
        kSVolts = kS;
        kVVoltsPerRps = kV;
        SparkMaxConfig config = new SparkMaxConfig();
        applyGains(config, kP, kI, kD);
        SparkUtil.tryUntilOk(3, "Shooter top " + top.getDeviceId(), () ->
            top.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
        SparkUtil.tryUntilOk(3, "Shooter bottom " + bottom.getDeviceId(), () ->
            bottom.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        // ONE limit on a SPARK: the smart limit, which acts on motor current.
        // It comes from the SUPPLY field, as in the constructor, because that is
        // the value the boot check holds to the motor's ceiling (a NEO 550's
        // 30 A). The stator value is for the TalonFX IOs and is not applied here.
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit((int) Math.round(supplyAmps));
        SparkUtil.tryUntilOk(3, "Shooter top " + top.getDeviceId(), () ->
            top.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
        SparkUtil.tryUntilOk(3, "Shooter bottom " + bottom.getDeviceId(), () ->
            bottom.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setNeutral() {
        top.set(0);
        bottom.set(0);
    }
}
