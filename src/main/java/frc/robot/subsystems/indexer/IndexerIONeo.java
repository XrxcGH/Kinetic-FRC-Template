package frc.robot.subsystems.indexer;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.robot.Constants.IndexerConstants;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Indexer} hardware: one open-loop roller.
 * Selected when {@link IndexerConstants#MOTOR_TYPE} is NEO.
 */
public class IndexerIONeo implements IndexerIO {

    private final SparkMax motor = new SparkMax(IndexerConstants.MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder;

    public IndexerIONeo() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(IndexerConstants.INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(IndexerConstants.SUPPLY_CURRENT_LIMIT)
            .voltageCompensation(12.0);
        SparkUtil.tryUntilOk(5, () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
        encoder = motor.getEncoder();
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        // A disconnected Spark reads ~0 V bus voltage. (No sim on this roller -
        // parity with IndexerIOTalonFX, which has none either.)
        inputs.connected = motor.getBusVoltage() > 4.0;
        inputs.velocityRps = encoder.getVelocity() / 60.0; // motor RPM -> rot/sec
        inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
        inputs.supplyCurrentAmps = motor.getOutputCurrent();
    }

    @Override public void setDutyCycle(double output) { motor.set(output); }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        // ONE limit on a Spark MAX, and it already acts on motor current, so the
        // stator number is the one that means anything here (see ArmIONeo).
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit((int) Math.round(statorAmps));
        SparkUtil.tryUntilOk(3, () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }
}
