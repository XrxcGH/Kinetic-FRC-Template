package frc.robot.subsystems.elevator;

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

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

import frc.robot.Constants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.hardware.Resolved;
import frc.robot.util.BootSeed;
import frc.robot.util.SparkUtil;

/**
 * NEO (Spark MAX) version of the {@link Elevator} hardware: two NEOs, right
 * following left, MAXMotion position in inches with on-controller kS/kV/kG
 * feedforward. Selected when {@link ElevatorConstants#MOTOR} is NEO.
 *
 * GAIN UNITS: {@link ElevatorConstants} gains are PHOENIX units (volts per DRUM
 * ROTATION). The REV loop runs voltage-compensated duty cycle over INCHES, so
 * kP/kI/kD are divided by (inches-per-drum-rotation x 12 V); kS/kG are volts
 * (direct); kV converts from V per drum-rot/s to V per inch/s.
 *
 * SIMULATION: mirrors ElevatorIOTalonFX - an {@link ElevatorSim} plant driven
 * through {@link SparkMaxSim} on the leader.
 */
public class ElevatorIONeo implements ElevatorIO {

    // Motor rotations -> carriage inches (drum inches per motor rotation).
    private static final double INCHES_PER_MOTOR_ROTATION =
        ElevatorConstants.INCHES_PER_DRUM_ROTATION / ElevatorConstants.GEAR_RATIO;
    /** Phoenix volts-per-drum-rotation -> REV duty-cycle-per-inch. */
    private static final double GAIN_SCALE = 1.0 / ElevatorConstants.INCHES_PER_DRUM_ROTATION / 12.0;

    private static final double SIM_DRUM_RADIUS_METERS =
        Units.inchesToMeters(ElevatorConstants.INCHES_PER_DRUM_ROTATION) / (2.0 * Math.PI);

    private final SparkMax leader = new SparkMax(ElevatorConstants.LEADER_ID, MotorType.kBrushless);
    private final SparkMax follower = new SparkMax(ElevatorConstants.FOLLOWER_ID, MotorType.kBrushless);
    private final RelativeEncoder leaderEncoder;
    private final RelativeEncoder followerEncoder;
    private final SparkClosedLoopController controller;
    private final ElevatorSim sim;
    private final SparkMaxSim sparkSim;
    private final SparkMaxSim followerSparkSim;

    public ElevatorIONeo() {
        SparkMaxConfig leaderConfig = new SparkMaxConfig();
        leaderConfig
            .inverted(ElevatorConstants.LEADER_INVERTED)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) Math.round(Resolved.Elevator.supplyCurrentLimit()))
            .voltageCompensation(12.0);
        leaderConfig.signals.warningsPeriodMs(SparkUtil.RESTART_REPORT_MS).primaryEncoderPositionAlwaysOn(true);
        leaderConfig.encoder
            .positionConversionFactor(INCHES_PER_MOTOR_ROTATION)
            .velocityConversionFactor(INCHES_PER_MOTOR_ROTATION / 60.0);
        applyGains(leaderConfig, ElevatorConstants.kP, ElevatorConstants.kI, ElevatorConstants.kD,
            ElevatorConstants.kS, Resolved.Elevator.kV(), ElevatorConstants.kG);
        leaderConfig.closedLoop.maxMotion
            .cruiseVelocity(Resolved.Elevator.maxVelocity())
            .maxAcceleration(Resolved.Elevator.maxAcceleration())
            // Profile-REGENERATION tolerance, NOT the at-target deadband (see ArmIONeo).
            .allowedProfileError(ElevatorConstants.MAXMOTION_PROFILE_TOLERANCE);
        leaderConfig.softLimit
            .forwardSoftLimit(ElevatorConstants.MAX_POSITION).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(ElevatorConstants.MIN_POSITION).reverseSoftLimitEnabled(true);

        SparkMaxConfig followerConfig = new SparkMaxConfig();
        followerConfig.apply(leaderConfig);
        followerConfig.follow(ElevatorConstants.LEADER_ID, ElevatorConstants.FOLLOWER_OPPOSES_LEADER);
        // The LEADER's soft limits govern travel. An OPPOSED follower counts the
        // opposite direction, so the copied limits would guard the wrong sign
        // region and block the follower's share of upward drive.
        followerConfig.softLimit
            .forwardSoftLimitEnabled(false)
            .reverseSoftLimitEnabled(false);

        BootSeed.askIfTurnedOn(NAME, leader); // before configure()
        SparkUtil.tryUntilOk(5, "Elevator leader " + leader.getDeviceId(), () ->
            leader.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
        SparkUtil.tryUntilOk(5, "Elevator follower " + follower.getDeviceId(), () ->
            follower.configure(followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

        leaderEncoder = leader.getEncoder();
        followerEncoder = follower.getEncoder();
        controller = leader.getClosedLoopController();
        // A Spark MAX keeps its encoder position across a code redeploy - see
        // BootSeed. Zeroing a raised carriage moves both soft limits up with it.
        BootSeed.Zero zero = BootSeed.spark(NAME, leader.getDeviceId(), ElevatorConstants.LEADER_INVERTED,
            0.0, INCHES_PER_MOTOR_ROTATION, Constants.REDEPLOY_DETECT_INCHES, "in");
        if (BootSeed.isFreshPowerCycle(zero, BootSeed.firstReading(leader, leaderEncoder))
                && BootSeed.writeStart(NAME, () -> leaderEncoder.setPosition(0) == REVLibError.kOk)) {
            // Only the leader says where the elevator is, but the two counts are compared (see ElevatorIOTalonFX).
            SparkUtil.tryUntilOk(5, "Elevator follower " + follower.getDeviceId(), () -> followerEncoder.setPosition(0));
            System.out.println("[Elevator] Boot: encoders zeroed - the carriage must be fully lowered.");
        }

        boolean simulation = RobotBase.isSimulation();
        sim = simulation
            ? new ElevatorSim(
                Resolved.Elevator.dcMotor(), ElevatorConstants.GEAR_RATIO, ElevatorConstants.SIM_CARRIAGE_MASS_KG,
                SIM_DRUM_RADIUS_METERS,
                Units.inchesToMeters(ElevatorConstants.MIN_POSITION),
                Units.inchesToMeters(ElevatorConstants.MAX_POSITION),
                true, Units.inchesToMeters(ElevatorConstants.MIN_POSITION))
            : null;
        sparkSim = simulation ? new SparkMaxSim(leader, Resolved.Elevator.dcMotor()) : null;
        followerSparkSim = simulation ? new SparkMaxSim(follower, Resolved.Elevator.dcMotor()) : null;
    }

    /** Phoenix-unit gains -> REV native units, applied to a config object. */
    private static void applyGains(SparkMaxConfig config,
            double kP, double kI, double kD, double kS, double kV, double kG) {
        config.closedLoop
            .pid(kP * GAIN_SCALE, kI * GAIN_SCALE, kD * GAIN_SCALE)
            .outputRange(-1, 1);
        // REV's on-controller feedforward is volts-based: kS/kG direct; kV from
        // V per drum-rot/s to V per inch/s.
        config.closedLoop.feedForward
            .kS(kS)
            .kV(kV / ElevatorConstants.INCHES_PER_DRUM_ROTATION)
            .kG(kG);
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        if (sim != null) {
            sim.setInput(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());
            sim.update(Constants.LOOP_PERIOD_SECS);
            // iterate() wants velocity in the encoder's CONVERTED units (in/s).
            double velocityInchesPerSec = Units.metersToInches(sim.getVelocityMetersPerSecond());
            sparkSim.iterate(velocityInchesPerSec,
                RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
            // Advance the FOLLOWER's encoder too (negated when opposed), or the
            // sides-out-of-sync Dashboard alert is permanently raised in sim.
            followerSparkSim.iterate(
                (ElevatorConstants.FOLLOWER_OPPOSES_LEADER ? -1.0 : 1.0) * velocityInchesPerSec,
                RobotController.getBatteryVoltage(), Constants.LOOP_PERIOD_SECS);
        }
        inputs.leaderConnected = sim != null || leader.getBusVoltage() > 4.0;
        inputs.leaderRestarted = SparkUtil.restarted(leader);
        inputs.noZeroAtBoot = BootSeed.gaveNoPosition(NAME);
        inputs.followerRestarted = SparkUtil.restarted(follower);
        inputs.followerConnected = sim != null || follower.getBusVoltage() > 4.0;
        inputs.positionInches = leaderEncoder.getPosition();
        // An OPPOSED follower spins (and counts) opposite its configured positive
        // direction - negate so both sides report carriage travel in the same
        // convention, keeping sidesInSync() and the Dashboard alert meaningful. Not tried on
        // a real robot: check it by hand (see FOLLOWER_OPPOSES_LEADER in Constants).
        inputs.followerPositionInches = (ElevatorConstants.FOLLOWER_OPPOSES_LEADER ? -1.0 : 1.0)
            * followerEncoder.getPosition();
        inputs.velocityInchesPerSec = leaderEncoder.getVelocity();
        inputs.appliedVolts = leader.getAppliedOutput() * leader.getBusVoltage();
        inputs.leaderSupplyCurrentAmps = leader.getOutputCurrent();
        inputs.followerSupplyCurrentAmps = follower.getOutputCurrent();
        inputs.temperatureCelsius = leader.getMotorTemperature();
    }

    @Override public void setPosition(double inches) { controller.setSetpoint(inches, ControlType.kMAXMotionPositionControl); }
    @Override public void setDutyCycle(double output) { leader.set(output); }
    @Override public void setNeutral() { leader.set(0); }
    @Override public void setVolts(double volts) { leader.setVoltage(volts); }

    @Override
    public void resetPosition(double inches) {
        leaderEncoder.setPosition(inches);
        followerEncoder.setPosition(inches);
        if (sparkSim != null) {
            // Keep the sim integrators in agreement or the reset is a no-op in sim.
            sparkSim.setPosition(inches);
            followerSparkSim.setPosition((ElevatorConstants.FOLLOWER_OPPOSES_LEADER ? -1.0 : 1.0) * inches);
        }
    }

    @Override
    public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) {
        SparkMaxConfig config = new SparkMaxConfig();
        applyGains(config, kP, kI, kD, kS, kV, kG);
        SparkUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceId(), () ->
            leader.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setMotionProfile(double maxVelocityInchesPerSec, double maxAccelInchesPerSec2) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion
            .cruiseVelocity(maxVelocityInchesPerSec)
            .maxAcceleration(maxAccelInchesPerSec2);
        SparkUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceId(), () ->
            leader.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    /** The MAXMotion profile-regeneration tolerance (NEO only; see the constructor). */
    @Override
    public void setProfileTolerance(double toleranceInches) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.closedLoop.maxMotion.allowedProfileError(toleranceInches);
        SparkUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceId(), () ->
            leader.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setCurrentLimits(double supplyAmps, double statorAmps) {
        // ONE limit on a SPARK: the smart limit, which acts on motor current.
        // It comes from the SUPPLY field, as in the constructor, because that is
        // the value the boot check holds to the motor's ceiling (a NEO 550's
        // 30 A). The stator value is for the TalonFX IOs and is not applied here.
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit((int) Math.round(supplyAmps));
        SparkUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceId(), () ->
            leader.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
        SparkUtil.tryUntilOk(3, "Elevator follower " + follower.getDeviceId(), () ->
            follower.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }

    @Override
    public void setSoftLimits(double minInches, double maxInches) {
        // LEADER only, deliberately: the constructor disables the follower's soft
        // limits because an opposed follower counts the other way and its copied
        // limits would block its share of upward drive.
        SparkMaxConfig config = new SparkMaxConfig();
        config.softLimit
            .forwardSoftLimit(maxInches).forwardSoftLimitEnabled(true)
            .reverseSoftLimit(minInches).reverseSoftLimitEnabled(true);
        SparkUtil.tryUntilOk(3, "Elevator leader " + leader.getDeviceId(), () ->
            leader.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
    }
}
