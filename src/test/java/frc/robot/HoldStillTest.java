package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.Superstructure.SuperState;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.endeffector.EndEffector;
import frc.robot.subsystems.endeffector.EndEffectorIO;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIO;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;

/**
 * Enabling the robot moves no mechanism, in teleop and in Test mode, wherever
 * somebody left it while the robot was disabled. The test sets the positions, as if
 * by hand, and looks at where each mechanism is told to go.
 */
class HoldStillTest {

    private static double elevatorAt, armAt, wristAt, turretAt, climberAt, intakeAt;

    private static Elevator elevator;
    private static Arm arm;
    private static Wrist wrist;
    private static Turret turret;
    private static Climber climber;
    private static Intake intake;
    private static EndEffector endEffector;
    private static Superstructure superstructure;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        elevator = new Elevator(new ElevatorIO() {
            @Override
            public void updateInputs(ElevatorIOInputs in) {
                in.positionInches = elevatorAt;
                in.followerPositionInches = elevatorAt;
            }
        });
        arm = new Arm(new ArmIO() {
            @Override public void updateInputs(ArmIOInputs in) { in.positionDeg = armAt; }
        });
        wrist = new Wrist(new WristIO() {
            @Override public void updateInputs(WristIOInputs in) { in.positionDeg = wristAt; }
        });
        turret = new Turret(new TurretIO() {
            @Override public void updateInputs(TurretIOInputs in) { in.positionDeg = turretAt; }
        });
        climber = new Climber(new ClimberIO() {
            @Override public void updateInputs(ClimberIOInputs in) { in.positionRotations = climberAt; }
        });
        intake = new Intake(new IntakeIO() {
            @Override public void updateInputs(IntakeIOInputs in) { in.pivotPositionDeg = intakeAt; }
        });
        endEffector = new EndEffector(new EndEffectorIO() {});
        superstructure = new Superstructure(
            new Swerve(new GyroIO() {}, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim()),
            elevator, arm, wrist, turret, new Shooter(new ShooterIO() {}), intake, new Indexer(new IndexerIO() {}),
            endEffector, climber);
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
    }

    @BeforeEach
    void disabledWithEverythingStowed() {
        enable(false);
        moveByHandTo(0, 0, 0, 0, 0, 0);
        superstructure.setScoreRelease(false);
        superstructure.setState(SuperState.START);
        loops(3);
    }

    private static void enable(boolean on) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(on);
        DriverStationSim.notifyNewData();
    }

    private static void loops(int n) {
        for (int i = 0; i < n; i++) {
            superstructure.periodic();
            elevator.periodic();
            arm.periodic();
            wrist.periodic();
            turret.periodic();
            climber.periodic();
            intake.periodic();
        }
    }

    private static void moveEverythingByHand() {
        moveByHandTo(21.0, 47.0, 13.0, -35.0, 6.0, 52.0);
    }

    /** In small steps: a jump looks like a motor controller that lost its zero. */
    private static void moveByHandTo(double elevatorTo, double armTo, double wristTo, double turretTo,
            double climberTo, double intakeTo) {
        double[] from = {elevatorAt, armAt, wristAt, turretAt, climberAt, intakeAt};
        for (int i = 1; i <= 20; i++) {
            double part = i / 20.0;
            elevatorAt = from[0] + (elevatorTo - from[0]) * part;
            armAt = from[1] + (armTo - from[1]) * part;
            wristAt = from[2] + (wristTo - from[2]) * part;
            turretAt = from[3] + (turretTo - from[3]) * part;
            climberAt = from[4] + (climberTo - from[4]) * part;
            intakeAt = from[5] + (intakeTo - from[5]) * part;
            loops(1);
        }
        loops(3);
    }

    private static void assertEveryTargetIsWhereItStands(String when) {
        assertEquals(21.0, elevator.getTargetInches(), 1e-9, "elevator, " + when);
        assertEquals(47.0, arm.getTargetDegrees(), 1e-9, "arm, " + when);
        assertEquals(13.0, wrist.getTargetDegrees(), 1e-9, "wrist, " + when);
        assertEquals(-35.0, turret.getTargetDegrees(), 1e-9, "turret, " + when);
        assertEquals(6.0, climber.getTargetRotations(), 1e-9, "climber, " + when);
        assertEquals(52.0, intake.getPivotTargetDegrees(), 1e-9, "intake, " + when);
    }

    @Test
    void enablingMovesNothingThatWasMovedByHand() {
        moveEverythingByHand();
        enable(true);
        loops(50);
        assertEveryTargetIsWhereItStands("50 loops after enabling, with nothing pressed");
    }

    /** It holds against gravity, so the target must not follow a mechanism that sinks. */
    @Test
    void onceEnabledTheTargetStays() {
        moveEverythingByHand();
        enable(true);
        loops(2);
        elevatorAt = 19.0;
        loops(5);
        assertEquals(21.0, elevator.getTargetInches(), 1e-9);
    }

    @Test
    void theFirstStateMovesThemAsBefore() {
        moveEverythingByHand();
        enable(true);
        loops(2);
        superstructure.setState(SuperState.IDLE);
        loops(1);
        assertEquals(ElevatorConstants.Preset.STOWED.inches(), elevator.getTargetInches(), 1e-9);
        assertEquals(ArmConstants.Preset.STOWED.degrees(), arm.getTargetDegrees(), 1e-9);
        assertEquals(6.0, climber.getTargetRotations(), 1e-9, "IDLE leaves the climber where it is");
    }

    /** Pushed past a soft limit by hand: even the small way back would be a movement. */
    @Test
    void aMechanismBeyondItsSoftLimitStaysThereToo() {
        moveByHandTo(ElevatorConstants.MAX_POSITION + 1.5, ArmConstants.MIN_ANGLE - 4.0, 0, 0, 0, 0);
        enable(true);
        loops(10);
        assertEquals(elevatorAt, elevator.getTargetInches(), 1e-9);
        assertEquals(armAt, arm.getTargetDegrees(), 1e-9);
    }

    @Test
    void aMechanismThatIsNotStowedIsNamed() {
        assertEquals(List.of(), superstructure.notStowed());
        moveByHandTo(21.0, 0, 0, 0, 0, 0);
        assertEquals(List.of("elevator"), superstructure.notStowed());
        moveEverythingByHand(); // the wrist is within a tenth of its travel
        assertEquals(List.of("elevator", "arm", "intake", "climber"), superstructure.notStowed());
    }

    /** Test mode straight after a state that left other targets behind. */
    @Test
    void testModeMovesNothing() {
        enable(true);
        superstructure.setState(SuperState.SCORE_HIGH);
        loops(2);
        moveEverythingByHand();
        superstructure.holdStill(); // what RobotContainer.setTestMode does
        superstructure.setState(SuperState.TEST);
        loops(50);
        assertEveryTargetIsWhereItStands("50 loops in Test mode");
    }

    /** Elevator, arm, and wrist must all have arrived before the piece is let go. */
    @Test
    void thePieceIsReleasedOnlyWhenEveryMechanismHasArrived() {
        enable(true);
        String[] names = {"elevator", "arm", "wrist", "none"};
        superstructure.setState(SuperState.SCORE_HIGH);
        for (int late = 0; late < names.length; late++) {
            superstructure.setScoreRelease(false);
            moveByHandTo(ElevatorConstants.Preset.HIGH.inches() - (late == 0 ? 5.0 : 0.0),
                ArmConstants.Preset.SCORE.degrees() - (late == 1 ? 20.0 : 0.0),
                WristConstants.Preset.SCORE.degrees() - (late == 2 ? 20.0 : 0.0), 0, 0, 0);
            double holding = endEffector.getCommandedSpeed();
            superstructure.setScoreRelease(true);
            loops(1);
            assertEquals(late == 3, endEffector.getCommandedSpeed() != holding, "not arrived: " + names[late]);
        }
    }
}
