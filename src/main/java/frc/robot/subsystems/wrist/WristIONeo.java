package frc.robot.subsystems.wrist;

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
import frc.robot.Constants.WristConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Wrist} hardware: MAXMotion position in
 * degrees with a per-cycle cosine gravity arbitrary FF (volts). Selected when
 * {@link WristConstants#MOTOR} is NEO.
 *
 * Gains in {@link WristConstants} are PHOENIX units (volts per mechanism
 * rotation) and are converted at this seam (/360 deg, /12 V); see
 * {@link frc.robot.subsystems.arm.ArmIONeo} for the pattern notes. Simulation
 * mirrors WristIOTalonFX via {@link SparkMaxSim}.
 */
public class WristIONeo implements WristIO {

    private static final double DEGREES_PER_MOTOR_ROTATION = 360.0 / WristConstants.GEAR_RATIO;
    private static final double GAIN_SCALE = 1.0 / 360.0 / 12.0;

    private final SparkMax motor = new SparkMax(WristConstants.MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;
    private final SingleJointedArmSim sim;
    private final SparkMaxSim sparkSim;

    private double kGVolts = WristConstants.kG;

    public WristIONeo() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(WristConstants.INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Wrist.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        config.signals.warningsPeriodMs(SparkUtil.RESTART_REPORT_MS).primaryEncoderPositionAlwaysOn(true);
        config.encoder
            .positionConversionFactor(DEGREES_PER_MOTOR_ROTATION)
            .velocityConversionFactor(DEGREES_PER_MOTOR_ROTATION / 60.0);
        applyGains(config, WristConstants.kP, WristConstants.kI, WristConstants.kD,
            WristConstants.kS, Resolved.Wrist.kV());
        config.closedLoop.maxMotion
            .cruiseVelocity(Resolved.Wrist.maxVelocity())
            .maxAcceleration(Resolved.Wrist.maxAcceleration())
            // Profile-REGENERATION tolerance, NOT the at-target deadband (see ArmIONeo).
            .allowedProfileError(WristConstants.MAXMOTION_PROFILE_TOLERANCE);
        config.softLimit
            .forwardSoftLimit(WristConstants.MAX_ANGLE).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(WristConstants.MIN_ANGLE).reverseSoftLimitEnabled(true);
        BootSeed.askIfTurnedOn(NAME, motor); // before configure()
        SparkUtil.tryUntilOk(5, "Wrist motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        encoder = motor.getEncoder();
        controller = motor.getClosedLoopController();
        // A Spark MAX keeps its encoder position across a code redeploy - see BootSeed.
        BootSeed.Zero zero = BootSeed.spark(NAME, motor.getDeviceId(), WristConstants.INVERTED,
            WristConstants.START_ANGLE, DEGREES_PER_MOTOR_ROTATION, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor, encoder))
                && BootSeed.writeStart(NAME, () -> encoder.setPosition(WristConstants.START_ANGLE) == REVLibError.kOk)) {
            System.out.println("[Wrist] Boot: encoder seeded to START_ANGLE ("
                + WristConstants.START_ANGLE + " deg) - the wrist must be resting on its hard stop.");
        }

        boolean simulation = RobotBase.isSimulation();
        sim = simulation
            ? new SingleJointedArmSim(
                Resolved.Wrist.dcMotor(), WristConstants.GEAR_RATIO,
                SingleJointedArmSim.estimateMOI(WristConstants.SIM_ARM_LENGTH_METERS, WristConstants.SIM_ARM_MASS_KG),
                WristConstants.SIM_ARM_LENGTH_METERS,
                Units.degreesToRadians(WristConstants.MIN_ANGLE),
                Units.degreesToRadians(WristConstants.MAX_ANGLE),
                WristConstants.SIM_SIMULATE_GRAVITY,
                Units.degreesToRadians(WristConstants.START_ANGLE))
            : null;
        sparkSim = simulation ? new SparkMaxSim(motor, Resolved.Wrist.dcMotor()) : null;
        if (sparkSim != null) {
            sparkSim.setPosition(WristConstants.START_ANGLE); // align the sim integrator with the seed
        }
    }

    private static void applyGains(SparkMaxConfig config,
            double kP, double kI, double kD, double kS, double kV) {
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
        config.closedLoop.feedForward.kS(kS).kV(kV / 360.0);
    }

    @Override
    public void updateInputs(WristIOInputs inputs) {
        if (sim != null) {
            sim.setInputVoltage(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            sparkSim.iterate(Math.toDegrees(sim.getVelocityRadPerSec()),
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
    public void setAngle(double degrees) {
        double gravityVolts = kGVolts
            * Math.cos(Math.toRadians(encoder.getPosition() + WristConstants.COSINE_OFFSET_DEG));
        controller.setSetpoint(degrees, ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot0, gravityVolts, ArbFFUnits.kVoltage);
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {
        kGVolts = kG;
        SparkMaxConfig config = new SparkMaxConfig();
        applyGains(config, kP, kI, kD, kS, kV);
        SparkUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion
            .cruiseVelocity(maxVelocityDegPerSec)
            .maxAcceleration(maxAccelDegPerSec2);
        SparkUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setProfileTolerance(double toleranceDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion.allowedProfileError(toleranceDegrees);
        SparkUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceId(), () ->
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
        SparkUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setSoftLimits(double minDegrees, double maxDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.softLimit
            .forwardSoftLimit(maxDegrees).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(minDegrees).reverseSoftLimitEnabled(true);
        SparkUtil.tryUntilOk(3, "Wrist motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override public void setDutyCycle(double output) { motor.set(output); }
    @Override public void setNeutral() { motor.set(0); }

    @Override
    public void resetPosition(double degrees) {
        encoder.setPosition(degrees);
        if (sparkSim != null) {
            sparkSim.setPosition(degrees);
        }
    }
}
