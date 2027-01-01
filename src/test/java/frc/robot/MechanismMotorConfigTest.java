package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.EndEffectorConstants;
import frc.robot.Constants.IndexerConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.arm.ArmIONeo;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.climber.ClimberIONeo;
import frc.robot.subsystems.climber.ClimberIOTalonFX;
import frc.robot.subsystems.elevator.ElevatorIONeo;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.endeffector.EndEffectorIONeo;
import frc.robot.subsystems.endeffector.EndEffectorIOTalonFX;
import frc.robot.subsystems.indexer.IndexerIONeo;
import frc.robot.subsystems.indexer.IndexerIOTalonFX;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.shooter.ShooterIONeo;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.turret.TurretIONeo;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.subsystems.wrist.WristIOTalonFX;

/**
 * What each mechanism tells its motor controllers, read back from them: brake or
 * coast, the direction, the current limits, and the travel limits. Without these
 * a heavy arm can fall, run the wrong way, or drive into its stop, and nothing
 * else in the tests notices. When you change one of these settings in a mechanism
 * on purpose, change its line here too.
 */
class MechanismMotorConfigTest {

    /** A mechanism without travel limits, such as a roller. */
    private static final double[] NONE = null;

    @BeforeAll static void hal() { assertTrue(HAL.initialize(500, 0)); }

    private static Object field(Object io, String name) {
        try {
            var field = io.getClass().getDeclaredField(name);
            field.setAccessible(true);
            return field.get(io);
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
    }

    /** {@code limits} is {min, max} in the units the motor counts in. */
    private static void talon(Object io, String name, boolean inverted, NeutralModeValue neutral,
            double supply, double stator, double[] limits) {
        TalonFX motor = (TalonFX) field(io, name);
        TalonFXConfiguration is = new TalonFXConfiguration();
        boolean answered = false;
        for (int i = 0; i < 20 && !answered; i++) { // the simulated controllers answer in real time
            answered = motor.getConfigurator().refresh(is, 1.0).isOK();
        }
        String who = io.getClass().getSimpleName() + " " + name;
        assertTrue(answered, who + " did not answer. Run the test again");
        assertEquals(inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive,
            is.MotorOutput.Inverted, who);
        assertEquals(neutral, is.MotorOutput.NeutralMode, who);
        assertTrue(is.CurrentLimits.SupplyCurrentLimitEnable && is.CurrentLimits.StatorCurrentLimitEnable,
            who + " current limits are on");
        // A robot with SPARKs chosen in Hardware has no stator number.
        if (Double.isFinite(stator)) {
            assertEquals(supply, is.CurrentLimits.SupplyCurrentLimit, 0.5, who);
            assertEquals(stator, is.CurrentLimits.StatorCurrentLimit, 0.5, who);
        }
        var soft = is.SoftwareLimitSwitch;
        assertEquals(limits != NONE, soft.ForwardSoftLimitEnable, who + " forward limit");
        assertEquals(limits != NONE, soft.ReverseSoftLimitEnable, who + " reverse limit");
        if (limits != NONE) {
            assertEquals(limits[0], soft.ReverseSoftLimitThreshold, 0.01, who);
            assertEquals(limits[1], soft.ForwardSoftLimitThreshold, 0.01, who);
        }
    }

    private static void spark(Object io, String name, boolean inverted, IdleMode idle, double supply,
            double[] limits) {
        var is = ((SparkMax) field(io, name)).configAccessor;
        String who = io.getClass().getSimpleName() + " " + name;
        assertEquals(inverted, is.getInverted(), who);
        assertEquals(idle, is.getIdleMode(), who);
        assertEquals((int) Math.round(supply), is.getSmartCurrentLimit(), who);
        assertEquals(limits != NONE, is.softLimit.getForwardSoftLimitEnabled(), who + " forward limit");
        assertEquals(limits != NONE, is.softLimit.getReverseSoftLimitEnabled(), who + " reverse limit");
        if (limits != NONE) {
            assertEquals(limits[0], is.softLimit.getReverseSoftLimit(), 0.01, who);
            assertEquals(limits[1], is.softLimit.getForwardSoftLimit(), 0.01, who);
        }
    }

    private static double[] range(double min, double max) { return new double[] {min, max}; }

    @Test
    void everyTalonFXMechanism() {
        var brake = NeutralModeValue.Brake;
        talon(new ArmIOTalonFX(), "motor", ArmConstants.INVERTED, brake,
            Resolved.Arm.supplyCurrentLimit(), Resolved.Arm.statorCurrentLimit(),
            range(ArmConstants.MIN_ANGLE / 360.0, ArmConstants.MAX_ANGLE / 360.0));
        ElevatorIOTalonFX elevator = new ElevatorIOTalonFX();
        talon(elevator, "leader", ElevatorConstants.LEADER_INVERTED, brake,
            Resolved.Elevator.supplyCurrentLimit(), Resolved.Elevator.statorCurrentLimit(),
            range(ElevatorConstants.MIN_POSITION / ElevatorConstants.INCHES_PER_DRUM_ROTATION,
                ElevatorConstants.MAX_POSITION / ElevatorConstants.INCHES_PER_DRUM_ROTATION));
        talon(elevator, "follower", ElevatorConstants.LEADER_INVERTED != ElevatorConstants.FOLLOWER_OPPOSES_LEADER,
            brake, Resolved.Elevator.supplyCurrentLimit(), Resolved.Elevator.statorCurrentLimit(), NONE);
        talon(new ClimberIOTalonFX(), "motor", ClimberConstants.INVERTED, brake,
            Resolved.Climber.supplyCurrentLimit(), Resolved.Climber.statorCurrentLimit(),
            range(ClimberConstants.MIN_POSITION, ClimberConstants.MAX_POSITION));
        talon(new WristIOTalonFX(), "motor", WristConstants.INVERTED, brake,
            Resolved.Wrist.supplyCurrentLimit(), Resolved.Wrist.statorCurrentLimit(),
            range(WristConstants.MIN_ANGLE / 360.0, WristConstants.MAX_ANGLE / 360.0));
        talon(new TurretIOTalonFX(), "motor", TurretConstants.INVERTED, brake,
            Resolved.Turret.supplyCurrentLimit(), Resolved.Turret.statorCurrentLimit(),
            range(TurretConstants.MIN_ANGLE / 360.0, TurretConstants.MAX_ANGLE / 360.0));
        IntakeIOTalonFX intake = new IntakeIOTalonFX();
        talon(intake, "pivot", IntakeConstants.PIVOT_INVERTED, brake,
            Resolved.IntakePivot.supplyCurrentLimit(), Resolved.IntakePivot.statorCurrentLimit(),
            range(IntakeConstants.PIVOT_MIN_ANGLE / 360.0, IntakeConstants.PIVOT_MAX_ANGLE / 360.0));
        talon(intake, "roller", IntakeConstants.ROLLER_INVERTED, brake,
            Resolved.IntakeRoller.supplyCurrentLimit(), Resolved.IntakeRoller.statorCurrentLimit(), NONE);
        talon(new IndexerIOTalonFX(), "motor", IndexerConstants.INVERTED, brake,
            Resolved.Indexer.supplyCurrentLimit(), Resolved.Indexer.statorCurrentLimit(), NONE);
        talon(new EndEffectorIOTalonFX(), "motor", EndEffectorConstants.INVERTED, brake,
            Resolved.EndEffector.supplyCurrentLimit(), Resolved.EndEffector.statorCurrentLimit(), NONE);
        ShooterIOTalonFX shooter = new ShooterIOTalonFX();
        talon(shooter, "top", ShooterConstants.TOP_INVERTED, NeutralModeValue.Coast,
            Resolved.Shooter.supplyCurrentLimit(), Resolved.Shooter.statorCurrentLimit(), NONE);
        talon(shooter, "bottom", ShooterConstants.BOTTOM_INVERTED, NeutralModeValue.Coast,
            Resolved.Shooter.supplyCurrentLimit(), Resolved.Shooter.statorCurrentLimit(), NONE);
    }

    @Test
    void everySparkMechanism() {
        var brake = IdleMode.kBrake;
        spark(new ArmIONeo(), "motor", ArmConstants.INVERTED, brake, Resolved.Arm.supplyCurrentLimit(),
            range(ArmConstants.MIN_ANGLE, ArmConstants.MAX_ANGLE));
        ElevatorIONeo elevator = new ElevatorIONeo();
        spark(elevator, "leader", ElevatorConstants.LEADER_INVERTED, brake, Resolved.Elevator.supplyCurrentLimit(),
            range(ElevatorConstants.MIN_POSITION, ElevatorConstants.MAX_POSITION));
        // The follower's direction is in its follow setting: see ElevatorFollowerTest.
        var follower = ((SparkMax) field(elevator, "follower")).configAccessor;
        assertEquals(brake, follower.getIdleMode(), "elevator follower");
        assertEquals((int) Math.round(Resolved.Elevator.supplyCurrentLimit()), follower.getSmartCurrentLimit(),
            "elevator follower");
        spark(new ClimberIONeo(), "motor", ClimberConstants.INVERTED, brake, Resolved.Climber.supplyCurrentLimit(),
            range(ClimberConstants.MIN_POSITION, ClimberConstants.MAX_POSITION));
        spark(new WristIONeo(), "motor", WristConstants.INVERTED, brake, Resolved.Wrist.supplyCurrentLimit(),
            range(WristConstants.MIN_ANGLE, WristConstants.MAX_ANGLE));
        spark(new TurretIONeo(), "motor", TurretConstants.INVERTED, brake, Resolved.Turret.supplyCurrentLimit(),
            range(TurretConstants.MIN_ANGLE, TurretConstants.MAX_ANGLE));
        IntakeIONeo intake = new IntakeIONeo();
        spark(intake, "pivot", IntakeConstants.PIVOT_INVERTED, brake, Resolved.IntakePivot.supplyCurrentLimit(),
            range(IntakeConstants.PIVOT_MIN_ANGLE, IntakeConstants.PIVOT_MAX_ANGLE));
        spark(intake, "roller", IntakeConstants.ROLLER_INVERTED, brake, Resolved.IntakeRoller.supplyCurrentLimit(), NONE);
        spark(new IndexerIONeo(), "motor", IndexerConstants.INVERTED, brake, Resolved.Indexer.supplyCurrentLimit(), NONE);
        spark(new EndEffectorIONeo(), "motor", EndEffectorConstants.INVERTED, brake,
            Resolved.EndEffector.supplyCurrentLimit(), NONE);
        ShooterIONeo shooter = new ShooterIONeo();
        spark(shooter, "top", ShooterConstants.TOP_INVERTED, IdleMode.kCoast, Resolved.Shooter.supplyCurrentLimit(), NONE);
        spark(shooter, "bottom", ShooterConstants.BOTTOM_INVERTED, IdleMode.kCoast,
            Resolved.Shooter.supplyCurrentLimit(), NONE);
        for (String motor : new String[] {"top", "bottom"}) { // with REV's own filter the speed is about 0.1 s old
            var encoder = ((SparkMax) field(shooter, motor)).configAccessor.encoder;
            assertEquals(10, encoder.getUvwMeasurementPeriod(), motor);
            assertEquals(2, encoder.getUvwAverageDepth(), motor);
        }
    }
}
