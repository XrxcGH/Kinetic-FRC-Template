package frc.robot.subsystems.indexer;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.robot.Constants.IndexerConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Indexer} hardware: one open-loop roller.
 * Selected when {@link IndexerConstants#MOTOR} is NEO.
 */
public class IndexerIONeo implements IndexerIO {

    private final SparkMax motor = new SparkMax(IndexerConstants.MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder;

    public IndexerIONeo() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(IndexerConstants.INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Indexer.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        SparkUtil.tryUntilOk(5, "Indexer motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
        encoder = motor.getEncoder();
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        // A disconnected Spark reads ~0 V bus voltage. (No sim on this roller -
        // parity with IndexerIOTalonFX, which has none either.)
        inputs.connected = motor.getBusVoltage() > 4.0;
        inputs.restarted = SparkUtil.restarted(motor);
        inputs.velocityRps = encoder.getVelocity() / 60.0; // motor RPM -> rot/sec
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.supplyCurrentAmps = motor.getOutputCurrent();
    }

    @Override public void setDutyCycle(double output) { motor.set(output); }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        // ONE limit on a SPARK: the smart limit, which acts on motor current.
        // It comes from the SUPPLY field, as in the constructor, because that is
        // the value the boot check holds to the motor's ceiling (a NEO 550's
        // 30 A). The stator value is for the TalonFX IOs and is not applied here.
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit((int) Math.round(supplyAmps));
        SparkUtil.tryUntilOk(3, "Indexer motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }
}
