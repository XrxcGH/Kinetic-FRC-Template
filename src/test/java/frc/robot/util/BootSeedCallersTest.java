package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.Function;
import java.util.function.Supplier;
import java.util.function.ToDoubleFunction;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIONeo;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.climber.ClimberIONeo;
import frc.robot.subsystems.climber.ClimberIOTalonFX;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIONeo;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIONeo;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.subsystems.wrist.WristIOTalonFX;

/**
 * Every mechanism, with either motor maker, asks {@link BootSeed} about the right numbers,
 * listens to the answer, and keeps the note up to date while it runs.
 */
class BootSeedCallersTest {
    @TempDir Path folder;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        assertNull(BootSeed.folder, "a simulation keeps no notes");
    }

    @AfterEach
    void likeASimulation() {
        BootSeed.folder = null;
        BootSeed.startOver();
    }

    private String note(String name) throws Exception { return Files.readString(folder.resolve("frc-zero-" + name)); }

    /** Builds the motor side as on a robot that was just turned on, and then the mechanism on top. */
    private <T> void check(String name, String controller, int canId, boolean inverted, double start,
            double perMotorTurn, Supplier<T> motorSide, Function<T, Mechanism> whole,
            ToDoubleFunction<T> read) throws Exception {
        String what = name + " with a " + controller;
        BootSeed.folder = folder;
        BootSeed.bootId = () -> "boot-" + controller;
        BootSeed.startOver();
        T io = motorSide.get();
        String[] parts = note(name).split(" ");
        String[] meaning = parts[3].split("/");
        assertEquals(controller, meaning[0], what);
        assertEquals(canId, Integer.parseInt(meaning[1]), what);
        assertEquals(inverted, Boolean.parseBoolean(meaning[2]), what);
        assertEquals(start, Double.parseDouble(meaning[3]), 1e-9, what);
        assertEquals(perMotorTurn, Double.parseDouble(meaning[4]), 1e-9, what);
        assertFalse(BootSeed.gaveNoPosition(name), what);
        for (int i = 0; i < 25; i++) {
            read.applyAsDouble(io);
            Thread.sleep(20); // the simulated controllers answer in real time
        }
        assertEquals(start, read.applyAsDouble(io), Math.max(0.02, Math.abs(start) / 50.0), what);

        Mechanism mechanism = whole.apply(io);
        mechanism.periodic();
        assertFalse(mechanism.isZeroLost(), what);
        // While it runs, the note follows it.
        BootSeed.remember(name, Double.NaN, true);
        assertTrue(note(name).contains(" LOST "), what);
        mechanism.periodic();
        assertFalse(note(name).contains(" LOST "), what);

        // The code starts again and cannot trust the position.
        BootSeed.startOver();
        BootSeed.isFreshPowerCycle(BootSeed.spark(name, 0, false, 0.0, 1.0, 1.0, ""), Double.NaN);
        mechanism.periodic();
        assertTrue(mechanism.isZeroLost(), what);
        assertTrue(note(name).contains(" LOST "), what);
    }

    @Test
    void theArm() throws Exception {
        ArmIO.ArmIOInputs in = new ArmIO.ArmIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("arm", spark ? "SPARK" : "TalonFX", ArmConstants.MOTOR_ID, ArmConstants.INVERTED,
                ArmConstants.START_ANGLE, 360.0 / ArmConstants.GEAR_RATIO,
                () -> spark ? new ArmIONeo() : new ArmIOTalonFX(), Arm::new,
                io -> { io.updateInputs(in); return in.positionDeg; });
        }
    }

    @Test
    void theWrist() throws Exception {
        WristIO.WristIOInputs in = new WristIO.WristIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("wrist", spark ? "SPARK" : "TalonFX", WristConstants.MOTOR_ID, WristConstants.INVERTED,
                WristConstants.START_ANGLE, 360.0 / WristConstants.GEAR_RATIO,
                () -> spark ? new WristIONeo() : new WristIOTalonFX(), Wrist::new,
                io -> { io.updateInputs(in); return in.positionDeg; });
        }
    }

    @Test
    void theIntake() throws Exception {
        IntakeIO.IntakeIOInputs in = new IntakeIO.IntakeIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("intake", spark ? "SPARK" : "TalonFX", IntakeConstants.PIVOT_ID, IntakeConstants.PIVOT_INVERTED,
                IntakeConstants.PIVOT_START_ANGLE, 360.0 / IntakeConstants.PIVOT_GEAR_RATIO,
                () -> spark ? new IntakeIONeo() : new IntakeIOTalonFX(), Intake::new,
                io -> { io.updateInputs(in); return in.pivotPositionDeg; });
        }
    }

    @Test
    void theTurret() throws Exception {
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("turret", spark ? "SPARK" : "TalonFX", TurretConstants.MOTOR_ID, TurretConstants.INVERTED,
                0.0, 360.0 / TurretConstants.GEAR_RATIO,
                () -> spark ? new TurretIONeo() : new TurretIOTalonFX(), Turret::new,
                io -> { io.updateInputs(in); return in.positionDeg; });
        }
    }

    @Test
    void theClimber() throws Exception {
        ClimberIO.ClimberIOInputs in = new ClimberIO.ClimberIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("climber", spark ? "SPARK" : "TalonFX", ClimberConstants.MOTOR_ID, ClimberConstants.INVERTED,
                0.0, 1.0 / ClimberConstants.GEAR_RATIO,
                () -> spark ? new ClimberIONeo() : new ClimberIOTalonFX(), Climber::new,
                io -> { io.updateInputs(in); return in.positionRotations; });
        }
    }

    @Test
    void theElevator() throws Exception {
        ElevatorIO.ElevatorIOInputs in = new ElevatorIO.ElevatorIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("elevator", spark ? "SPARK" : "TalonFX", ElevatorConstants.LEADER_ID, ElevatorConstants.LEADER_INVERTED,
                0.0, ElevatorConstants.INCHES_PER_DRUM_ROTATION / ElevatorConstants.GEAR_RATIO,
                () -> spark ? new ElevatorIONeo() : new ElevatorIOTalonFX(), Elevator::new,
                io -> { io.updateInputs(in); return in.positionInches; });
        }
    }
}