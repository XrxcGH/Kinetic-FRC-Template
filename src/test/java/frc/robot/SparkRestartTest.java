package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.revrobotics.sim.SparkSimFaultManager;
import com.revrobotics.spark.SparkBase.Warnings;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.hal.HAL;

import frc.robot.subsystems.arm.ArmIONeo;
import frc.robot.subsystems.climber.ClimberIONeo;
import frc.robot.subsystems.elevator.ElevatorIONeo;
import frc.robot.subsystems.endeffector.EndEffectorIONeo;
import frc.robot.subsystems.indexer.IndexerIONeo;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.shooter.ShooterIONeo;
import frc.robot.subsystems.turret.TurretIONeo;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.util.SparkUtil;

/** Every SPARK MAX of a mechanism reports that it lost power, and one that counts a position reports it fast. */
class SparkRestartTest {

    private static final Warnings NONE = new Warnings(0);
    private static final Warnings HAS_RESET = new Warnings(1 << 6);

    /** One motor of an IO class, and the input that says it restarted. */
    private record Motor(Object io, String motor, String input, boolean countsAPosition) {}

    private static List<Motor> motors;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        assertTrue(HAS_RESET.hasReset);
        Object elevator = new ElevatorIONeo();
        Object intake = new IntakeIONeo();
        Object shooter = new ShooterIONeo();
        motors = List.of(
            new Motor(elevator, "leader", "leaderRestarted", true),
            new Motor(elevator, "follower", "followerRestarted", false),
            new Motor(new ArmIONeo(), "motor", "restarted", true),
            new Motor(new WristIONeo(), "motor", "restarted", true),
            new Motor(new TurretIONeo(), "motor", "restarted", true),
            new Motor(intake, "pivot", "pivotRestarted", true),
            new Motor(intake, "roller", "rollerRestarted", false),
            new Motor(shooter, "top", "restarted", false),
            new Motor(shooter, "bottom", "restarted", false),
            new Motor(new IndexerIONeo(), "motor", "restarted", false),
            new Motor(new EndEffectorIONeo(), "motor", "restarted", false),
            new Motor(new ClimberIONeo(), "motor", "restarted", true));
    }

    private static SparkMax spark(Motor motor) throws ReflectiveOperationException {
        var field = motor.io.getClass().getDeclaredField(motor.motor);
        field.setAccessible(true);
        return (SparkMax) field.get(motor.io);
    }

    /** Reads the inputs once, and says whether they report a restart. */
    private static boolean reported(Motor motor) throws ReflectiveOperationException {
        for (var update : motor.io.getClass().getMethods()) {
            if (update.getName().equals("updateInputs")) {
                var type = update.getParameterTypes()[0].getDeclaredConstructor();
                type.setAccessible(true);
                Object inputs = type.newInstance();
                update.invoke(motor.io, inputs);
                return inputs.getClass().getField(motor.input).getBoolean(inputs);
            }
        }
        throw new NoSuchMethodException("updateInputs");
    }

    @Test
    void everySparkReportsARestart() throws ReflectiveOperationException {
        for (Motor motor : motors) {
            String name = motor.io.getClass().getSimpleName() + "." + motor.motor;
            var sim = new SparkSimFaultManager(spark(motor));
            assertFalse(reported(motor), name + " did not restart");
            sim.setStickyWarnings(HAS_RESET);
            assertTrue(reported(motor), name);
            sim.setStickyWarnings(NONE);
            assertFalse(reported(motor), name + ": one restart is one report");
        }
    }

    @Test
    void aSparkThatCountsAPositionReportsItFast() throws ReflectiveOperationException {
        for (Motor motor : motors) {
            if (motor.countsAPosition) {
                String name = motor.io.getClass().getSimpleName() + "." + motor.motor;
                var signals = spark(motor).configAccessor.signals;
                assertEquals(SparkUtil.RESTART_REPORT_MS, signals.getWarningsPeriodMs(), name);
                assertTrue(signals.getPrimaryEncoderPositionAlwaysOn(), name + " sends its position before anybody asks");
            }
        }
    }
}
