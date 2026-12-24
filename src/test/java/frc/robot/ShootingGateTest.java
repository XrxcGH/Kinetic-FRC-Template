package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.ShooterConstants;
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
 * The SHOOT button feeds a game piece only when the shot can score: flywheel at
 * speed, turret on target, aim inside the turret's travel, distance inside the
 * table. The turret and the flywheel here are perfect unless a test spoils them.
 */
class ShootingGateTest {

    private static double flywheelFactor; // 1.0 = exactly the asked speed
    private static double turretErrorDeg;
    private static double turretExtraDegPerSec;
    private static double turretMaxDegPerSec;

    private static String held = ""; // why the last held loop did not feed

    private static Swerve swerve;
    private static Turret turret;
    private static Shooter shooter;
    private static Indexer indexer;
    private static Superstructure superstructure;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        swerve = new Swerve(new GyroIO() {}, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        turret = new Turret(new TurretIO() {
            private double angle;
            private double velocity;

            @Override
            public void setAngle(double degrees, double velocityRps) {
                velocity = Math.max(-turretMaxDegPerSec,
                    Math.min(turretMaxDegPerSec, (degrees - angle) / Constants.LOOP_PERIOD_SECS));
                angle += velocity * Constants.LOOP_PERIOD_SECS;
            }

            @Override
            public void updateInputs(TurretIOInputs in) {
                in.connected = true;
                in.positionDeg = angle + turretErrorDeg;
                in.velocityDegPerSec = velocity + turretExtraDegPerSec;
            }
        });
        shooter = new Shooter(new ShooterIO() {
            private double top;
            private double bottom;

            @Override
            public void setVelocity(double topRps, double bottomRps) {
                top = topRps;
                bottom = bottomRps;
            }

            @Override
            public void updateInputs(ShooterIOInputs in) {
                in.topConnected = in.bottomConnected = true;
                in.topRps = top * flywheelFactor;
                in.bottomRps = bottom * flywheelFactor;
            }
        });
        indexer = new Indexer(new IndexerIO() {});
        superstructure = new Superstructure(swerve, new Elevator(new ElevatorIO() {}), new Arm(new ArmIO() {}),
            new Wrist(new WristIO() {}), turret, shooter, new Intake(new IntakeIO() {}), indexer,
            new EndEffector(new EndEffectorIO() {}), new Climber(new ClimberIO() {}));
        superstructure.setState(SuperState.SHOOT);
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    @BeforeEach
    void reset() {
        flywheelFactor = 1.0;
        turretErrorDeg = 0.0;
        turretExtraDegPerSec = 0.0;
        turretMaxDegPerSec = 1200.0; // a bigger jump looks like a motor controller that lost its zero
        stand(3.0, 180.0);
        feeds(50, new ChassisSpeeds());
    }

    /** This far from the target, in front of it. At 180 degrees the robot faces the target. */
    private static void stand(double metersAway, double headingDeg) {
        swerve.resetPose(new Pose2d(ShooterConstants.TARGET_POSITION.getX() + metersAway,
            ShooterConstants.TARGET_POSITION.getY(), Rotation2d.fromDegrees(headingDeg)));
    }

    /** In how many of these loops the indexer fed, while the robot drives like this (field directions). */
    private static int feeds(int loops, ChassisSpeeds field) {
        int fed = 0;
        for (int i = 0; i < loops; i++) {
            SimHooks.stepTiming(Constants.LOOP_PERIOD_SECS);
            swerve.driveFieldRelative(field);
            superstructure.periodic();
            turret.periodic();
            shooter.periodic();
            swerve.periodic();
            if (indexer.getCommandedSpeed() != 0.0) {
                fed++;
            } else {
                held = "at speed " + shooter.isAtSpeed() + ", turret on target " + turret.isAtTarget()
                    + ", clamped " + turret.isTargetClamped() + ", in range " + superstructure.isShotInTableRange()
                    + ", pose " + swerve.getPose();
            }
        }
        return fed;
    }

    private static int feeds() { return feeds(50, new ChassisSpeeds()); }

    @Test
    void aGoodShotIsTaken() { assertEquals(50, feeds()); }

    @Test
    void aSlowFlywheelHoldsThePiece() {
        flywheelFactor = 0.8;
        feeds(5, new ChassisSpeeds()); // "at speed" changes only after AT_SPEED_DEBOUNCE_SEC
        assertEquals(0, feeds());
    }

    @Test
    void aTurretBesideTheTargetHoldsThePiece() {
        turretErrorDeg = 15.0;
        feeds(2, new ChassisSpeeds());
        assertEquals(0, feeds());
    }

    @Test
    void aTurretSweepingThroughTheAimHoldsThePiece() {
        turretExtraDegPerSec = 60.0;
        feeds(2, new ChassisSpeeds());
        assertEquals(0, feeds());
    }

    @Test
    void aDistanceOutsideTheTableHoldsThePiece() {
        stand(ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS[ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS.length - 1][0] + 2.0,
            180.0);
        feeds(2, new ChassisSpeeds());
        assertEquals(0, feeds());
        assertFalse(superstructure.isShotInTableRange());
    }

    /** After a jump of the aim, no piece may leave while the turret still sweeps to the new one. */
    @Test
    void aStepOfTheAimHoldsThePieceUntilTheTurretIsThere() {
        turretMaxDegPerSec = 300.0; // 30 degrees in 5 loops
        stand(3.0, 150.0);
        int fed = 0;
        for (int i = 0; i < 40; i++) {
            if (feeds(1, new ChassisSpeeds()) == 1) {
                fed++;
                assertEquals(turret.getTargetDegrees(), turret.getAngleDegrees(),
                    Constants.TurretConstants.ALLOWED_ERROR, "loop " + i);
            }
        }
        assertTrue(fed > 20, "and then it shoots: " + fed);
    }

    /** The turret has to turn to follow the target, and that is not "still moving to the aim". */
    @Test
    void shootingWhileDrivingSidewaysOrTurningWorks() {
        for (double speed : new double[] {1.0, 1.5}) {
            stand(3.0, 180.0);
            feeds(40, new ChassisSpeeds(0.0, speed, 0.0)); // up to speed
            stand(3.0, 180.0);
            feeds(10, new ChassisSpeeds(0.0, speed, 0.0)); // resetting the pose is a jump of the aim
            int fed = feeds(30, new ChassisSpeeds(0.0, speed, 0.0));
            assertTrue(fed >= 28, speed + " m/s sideways: fed in " + fed + " of 30 loops; " + held);
        }
        stand(3.0, 180.0);
        feeds(50, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40)));
        int fed = feeds(50, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40)));
        assertTrue(fed >= 48, "turning at 40 degrees per second: fed in " + fed + " of 50 loops; " + held);

        for (double error : new double[] {-3.0, 3.0}) { // following, but beside the target
            turretErrorDeg = error;
            feeds(2, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40)));
            assertEquals(0, feeds(10, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40))), error + " degrees off");
        }
    }
}
