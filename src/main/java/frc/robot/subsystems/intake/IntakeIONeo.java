package frc.robot.subsystems.intake;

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

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Intake} hardware: a MAXMotion pivot
 * (degrees, per-cycle cosine gravity arbitrary FF) + a duty-cycle roller.
 * Selected when {@link IntakeConstants#PIVOT_MOTOR} is NEO.
 *
 * Pivot gains in {@link IntakeConstants} are PHOENIX units (volts per mechanism
 * rotation), converted at this seam (/360 deg, /12 V). Pivot simulation mirrors
 * IntakeIOTalonFX via {@link SparkMaxSim}.
 */
public class IntakeIONeo implements IntakeIO {

    private static final double DEGREES_PER_MOTOR_ROTATION = 360.0 / IntakeConstants.PIVOT_GEAR_RATIO;
    private static final double GAIN_SCALE = 1.0 / 360.0 / 12.0;

    private final SparkMax pivot = new SparkMax(IntakeConstants.PIVOT_ID, MotorType.kBrushless);
    private final SparkMax roller = new SparkMax(IntakeConstants.ROLLER_ID, MotorType.kBrushless);
    private final RelativeEncoder pivotEncoder;
    private final RelativeEncoder rollerEncoder; // jam detection
    private final SparkClosedLoopController pivotController;
    private final SingleJointedArmSim pivotSim;
    private final SparkMaxSim pivotSparkSim;

    private double kGVolts = IntakeConstants.PIVOT_kG;

    public IntakeIONeo() {
        SparkMaxConfig pivotConfig = new SparkMaxConfig();
        pivotConfig
            .inverted(IntakeConstants.PIVOT_INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.IntakePivot.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        pivotConfig.signals.warningsPeriodMs(SparkUtil.RESTART_REPORT_MS).primaryEncoderPositionAlwaysOn(true);
        pivotConfig.encoder
            .positionConversionFactor(DEGREES_PER_MOTOR_ROTATION)
            .velocityConversionFactor(DEGREES_PER_MOTOR_ROTATION / 60.0);
        applyPivotGains(pivotConfig, IntakeConstants.PIVOT_kP, IntakeConstants.PIVOT_kI, IntakeConstants.PIVOT_kD);
        pivotConfig.closedLoop.maxMotion
            .cruiseVelocity(Resolved.IntakePivot.maxVelocity())
            .maxAcceleration(Resolved.IntakePivot.maxAcceleration())
            // Profile-REGENERATION tolerance, NOT the at-target deadband (see ArmIONeo).
            .allowedProfileError(IntakeConstants.PIVOT_MAXMOTION_PROFILE_TOLERANCE);
        pivotConfig.softLimit
            .forwardSoftLimit(IntakeConstants.PIVOT_MAX_ANGLE).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(IntakeConstants.PIVOT_MIN_ANGLE).reverseSoftLimitEnabled(true);
        BootSeed.askIfTurnedOn(NAME, pivot); // before configure()
        SparkUtil.tryUntilOk(5, "Intake pivot " + pivot.getDeviceId(), () ->
            pivot.configure(pivotConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        SparkMaxConfig rollerConfig = new SparkMaxConfig();
        rollerConfig
            .inverted(IntakeConstants.ROLLER_INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.IntakeRoller.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        SparkUtil.tryUntilOk(5, "Intake roller " + roller.getDeviceId(), () ->
            roller.configure(rollerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        pivotEncoder = pivot.getEncoder();
        rollerEncoder = roller.getEncoder();
        pivotController = pivot.getClosedLoopController();
        // A Spark MAX keeps its encoder position across a code redeploy - see
        // BootSeed. Redeploying with the intake deployed would call "down" the
        // retracted angle.
        BootSeed.Zero zero = BootSeed.spark(NAME, pivot.getDeviceId(), IntakeConstants.PIVOT_INVERTED,
            IntakeConstants.PIVOT_START_ANGLE, DEGREES_PER_MOTOR_ROTATION, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(pivot, pivotEncoder))
                && BootSeed.writeStart(NAME, () -> pivotEncoder.setPosition(IntakeConstants.PIVOT_START_ANGLE) == REVLibError.kOk)) {
            System.out.println("[Intake] Boot: pivot encoder seeded to PIVOT_START_ANGLE ("
                + IntakeConstants.PIVOT_START_ANGLE + " deg) - the intake must be resting on its hard stop.");
        }

        boolean simulation = RobotBase.isSimulation();
        pivotSim = simulation
            ? new SingleJointedArmSim(
                Resolved.IntakePivot.dcMotor(), IntakeConstants.PIVOT_GEAR_RATIO,
                SingleJointedArmSim.estimateMOI(IntakeConstants.SIM_ARM_LENGTH_METERS, IntakeConstants.SIM_ARM_MASS_KG),
                IntakeConstants.SIM_ARM_LENGTH_METERS,
                Units.degreesToRadians(IntakeConstants.PIVOT_MIN_ANGLE),
                Units.degreesToRadians(IntakeConstants.PIVOT_MAX_ANGLE),
                false, Units.degreesToRadians(IntakeConstants.PIVOT_START_ANGLE))
            : null;
        pivotSparkSim = simulation ? new SparkMaxSim(pivot, Resolved.IntakePivot.dcMotor()) : null;
        if (pivotSparkSim != null) {
            pivotSparkSim.setPosition(IntakeConstants.PIVOT_START_ANGLE); // align sim integrator with the seed
        }
    }

    private static void applyPivotGains(SparkMaxConfig config, double kP, double kI, double kD) {
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        if (pivotSim != null) {
            pivotSim.setInputVoltage(pivotSparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
            pivotSim.update(Constants.LOOP_PERIOD_SECS);
            pivotSparkSim.iterate(Math.toDegrees(pivotSim.getVelocityRadPerSec()),
                RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
        }
        inputs.pivotConnected = pivotSim != null || pivot.getBusVoltage() > 4.0;
        inputs.pivotRestarted = SparkUtil.restarted(pivot);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        inputs.pivotPositionDeg = pivotEncoder.getPosition();
        inputs.pivotVelocityDegPerSec = pivotEncoder.getVelocity();
        inputs.pivotAppliedVolts = pivot.getAppliedOutput() * pivot.getBusVoltage();
        inputs.pivotSupplyCurrentAmps = pivot.getOutputCurrent();

        inputs.rollerRestarted = SparkUtil.restarted(roller);
        inputs.rollerConnected = pivotSim != null || roller.getBusVoltage() > 4.0;
        inputs.rollerAppliedVolts = roller.getAppliedOutput() * roller.getBusVoltage();
        // A Spark MAX reports MOTOR current, so this one reading is both the
        // supply figure the dashboard shows and the stator figure the jam
        // detector needs. On a TalonFX those are two different signals.
        inputs.rollerSupplyCurrentAmps = roller.getOutputCurrent();
        inputs.rollerStatorCurrentAmps = roller.getOutputCurrent();
        // No conversion factor is set on the roller, so this is motor RPM.
        // Divide to rot/s to match the TalonFX IO and the stall threshold.
        inputs.rollerVelocityRps = rollerEncoder.getVelocity() / 60.0;
    }

    @Override
    public void setPivotAngle(double degrees) {
        double gravityVolts = kGVolts
            * Math.cos(Math.toRadians(pivotEncoder.getPosition() + IntakeConstants.PIVOT_COSINE_OFFSET_DEG));
        pivotController.setSetpoint(degrees, ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot0, gravityVolts, ArbFFUnits.kVoltage);
    }

    @Override
    public void setPivotGains(double kP, double kI, double kD, double kG) {
        kGVolts = kG;
        SparkMaxConfig config = new SparkMaxConfig();
        applyPivotGains(config, kP, kI, kD);
        SparkUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceId(), () ->
            pivot.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setPivotMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion
            .cruiseVelocity(maxVelocityDegPerSec)
            .maxAcceleration(maxAccelDegPerSec2);
        SparkUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceId(), () ->
            pivot.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setPivotProfileTolerance(double toleranceDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion.allowedProfileError(toleranceDegrees);
        SparkUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceId(), () ->
            pivot.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setPivotSoftLimits(double minDegrees, double maxDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.softLimit
            .forwardSoftLimit(maxDegrees).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(minDegrees).reverseSoftLimitEnabled(true);
        SparkUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceId(), () ->
            pivot.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setCurrentLimits(double pivotSupplyAmps, double pivotStatorAmps,
            double rollerSupplyAmps, double rollerStatorAmps) {
        // ONE limit on a SPARK: the smart limit, which acts on motor current.
        // It comes from the SUPPLY field, as in the constructor, because that is
        // the value the boot check holds to the motor's ceiling (a NEO 550's
        // 30 A). The stator value is for the TalonFX IOs and is not applied here.
        SparkMaxConfig pivotConfig = new SparkMaxConfig();
        pivotConfig.smartCurrentLimit((int) Math.round(pivotSupplyAmps));
        SparkUtil.tryUntilOk(3, "Intake pivot " + pivot.getDeviceId(), () ->
            pivot.configure(pivotConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
        SparkMaxConfig rollerConfig = new SparkMaxConfig();
        rollerConfig.smartCurrentLimit((int) Math.round(rollerSupplyAmps));
        SparkUtil.tryUntilOk(3, "Intake roller " + roller.getDeviceId(), () ->
            roller.configure(rollerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override public void setPivotNeutral() { pivot.set(0); }
    @Override public void setRoller(double dutyCycle) { roller.set(dutyCycle); }
}
