package frc.robot.subsystems.arm;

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
import frc.robot.Constants.ArmConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Arm} hardware: MAXMotion position in
 * degrees with a cosine gravity feedforward applied per-cycle as arbitrary FF
 * (volts). Selected when {@link ArmConstants#MOTOR} is NEO.
 *
 * GAIN UNITS: {@link ArmConstants} gains are in the PHOENIX convention (volts
 * per mechanism ROTATION). This IO converts them at the seam - the REV loop
 * runs voltage-compensated duty cycle over DEGREES, so kP/kI/kD are divided by
 * (360 deg/rot x 12 V). One set of constants serves both vendors.
 *
 * SIMULATION: mirrors ArmIOTalonFX - a {@link SingleJointedArmSim} plant driven
 * through {@link SparkMaxSim}, so the NEO path is exercised by simulateJava and
 * the unit tests instead of running for the first time on a real robot.
 */
public class ArmIONeo implements ArmIO {

    private static final double DEGREES_PER_MOTOR_ROTATION = 360.0 / ArmConstants.GEAR_RATIO;
    /** Phoenix volts-per-mechanism-rotation -> REV duty-cycle-per-degree. */
    private static final double GAIN_SCALE = 1.0 / 360.0 / 12.0;

    private final SparkMax motor = new SparkMax(ArmConstants.MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;
    private final SingleJointedArmSim sim;
    private final SparkMaxSim sparkSim;

    private double kGVolts = ArmConstants.kG;

    public ArmIONeo() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(ArmConstants.INVERTED)
            .idleMode(IdleMode.kBrake)
            // REFERENCE for every XxxIONeo: a Spark MAX has ONE current limit and
            // it already acts on MOTOR current, so it does the job the TalonFX
            // classes need a separate stator limit for. There is no second number
            // to set here. See ElevatorConstants for what the two limits mean.
            .smartCurrentLimit((int) Math.round(Resolved.Arm.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        config.signals.warningsPeriodMs(SparkUtil.RESTART_REPORT_MS).primaryEncoderPositionAlwaysOn(true);
        config.encoder
            .positionConversionFactor(DEGREES_PER_MOTOR_ROTATION)
            .velocityConversionFactor(DEGREES_PER_MOTOR_ROTATION / 60.0);
        applyGains(config, ArmConstants.kP, ArmConstants.kI, ArmConstants.kD,
            ArmConstants.kS, Resolved.Arm.kV());
        config.closedLoop.maxMotion
            .cruiseVelocity(Resolved.Arm.maxVelocity())
            .maxAcceleration(Resolved.Arm.maxAcceleration())
            // Profile-REGENERATION tolerance, NOT the at-target deadband: feeding
            // the tight ALLOWED_ERROR here regenerates the profile every cycle
            // and throttles the mechanism to a few percent of cruise speed.
            .allowedProfileError(ArmConstants.MAXMOTION_PROFILE_TOLERANCE);
        config.softLimit
            .forwardSoftLimit(ArmConstants.MAX_ANGLE).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(ArmConstants.MIN_ANGLE).reverseSoftLimitEnabled(true);
        BootSeed.askIfTurnedOn(NAME, motor); // before configure()
        SparkUtil.tryUntilOk(5, "Arm motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        encoder = motor.getEncoder();
        controller = motor.getClosedLoopController();
        // A Spark MAX keeps its encoder position across a code redeploy just
        // like a TalonFX does, so the same guard applies. See BootSeed.
        BootSeed.Zero zero = BootSeed.spark(NAME, motor.getDeviceId(), ArmConstants.INVERTED,
            ArmConstants.START_ANGLE, DEGREES_PER_MOTOR_ROTATION, Constants.REDEPLOY_DETECT_DEG, "deg");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(motor, encoder))
                && BootSeed.writeStart(NAME, () -> encoder.setPosition(ArmConstants.START_ANGLE) == REVLibError.kOk)) {
            System.out.println("[Arm] Boot: encoder seeded to START_ANGLE ("
                + ArmConstants.START_ANGLE + " deg) - the arm must be resting on its hard stop.");
        }

        boolean simulation = RobotBase.isSimulation();
        sim = simulation
            ? new SingleJointedArmSim(
                Resolved.Arm.dcMotor(), ArmConstants.GEAR_RATIO,
                SingleJointedArmSim.estimateMOI(ArmConstants.SIM_ARM_LENGTH_METERS, ArmConstants.SIM_ARM_MASS_KG),
                ArmConstants.SIM_ARM_LENGTH_METERS,
                Units.degreesToRadians(ArmConstants.MIN_ANGLE),
                Units.degreesToRadians(ArmConstants.MAX_ANGLE),
                ArmConstants.SIM_SIMULATE_GRAVITY,
                Units.degreesToRadians(ArmConstants.START_ANGLE))
            : null;
        sparkSim = simulation ? new SparkMaxSim(motor, Resolved.Arm.dcMotor()) : null;
        if (sparkSim != null) {
            // iterate() integrates position in the SIM's own state, ignoring
            // encoder.setPosition - align it with the boot seed or the seed is a no-op.
            sparkSim.setPosition(ArmConstants.START_ANGLE);
        }
    }

    /** Phoenix-unit gains -> REV native units, applied to a config object. */
    private static void applyGains(SparkMaxConfig config,
            double kP, double kI, double kD, double kS, double kV) {
        // NOTE: kP converts exactly; kD's derivative TIME BASE differs between
        // vendors - verify damping on the robot. kS is volts (direct); kV is
        // volts per mechanism rot/s -> volts per deg/s.
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
        config.closedLoop.feedForward.kS(kS).kV(kV / 360.0);
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        if (sim != null) {
            sim.setInputVoltage(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            // iterate() wants velocity in the encoder's CONVERTED units (deg/s).
            sparkSim.iterate(Math.toDegrees(sim.getVelocityRadPerSec()),
                RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
        }
        // A disconnected Spark reads ~0 V bus voltage; in sim the SparkSim
        // supplies it. (REV has no cheap explicit "connected" signal.)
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
        // Cosine gravity FF (volts) at the measured angle; COSINE_OFFSET_DEG makes
        // (angle + offset) == 0 when the arm is horizontal.
        double gravityVolts = kGVolts
            * Math.cos(Math.toRadians(encoder.getPosition() + ArmConstants.COSINE_OFFSET_DEG));
        controller.setSetpoint(degrees, ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot0, gravityVolts, ArbFFUnits.kVoltage);
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {
        kGVolts = kG; // applied per-cycle as arbitrary FF
        SparkMaxConfig config = new SparkMaxConfig();
        applyGains(config, kP, kI, kD, kS, kV);
        SparkUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setMotionProfile(double maxVelocityDegPerSec, double maxAccelDegPerSec2) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion
            .cruiseVelocity(maxVelocityDegPerSec)
            .maxAcceleration(maxAccelDegPerSec2);
        SparkUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setProfileTolerance(double toleranceDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion.allowedProfileError(toleranceDegrees);
        SparkUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceId(), () ->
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
        SparkUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setSoftLimits(double minDegrees, double maxDegrees) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.softLimit
            .forwardSoftLimit(maxDegrees).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(minDegrees).reverseSoftLimitEnabled(true);
        SparkUtil.tryUntilOk(3, "Arm motor " + motor.getDeviceId(), () ->
            motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override public void setDutyCycle(double output) { motor.set(output); }
    @Override public void setNeutral() { motor.set(0); }

    @Override
    public void resetPosition(double degrees) {
        encoder.setPosition(degrees);
        if (sparkSim != null) {
            sparkSim.setPosition(degrees); // keep the sim's integrator in agreement
        }
    }
}
