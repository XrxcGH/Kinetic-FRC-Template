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
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.ShooterConstants;
import frc.robot.Superstructure.SuperState;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;

/**
 * The SHOOT button feeds a game piece only when the shot can score: flywheel at
 * speed, turret on target, aim inside the turret's travel, distance inside the
 * table. The turret and the flywheel here are perfect unless a test spoils them, or
 * unless it asks for the template's own turret (see {@link ShippedTurret}).
 */
class ShootingGateTest {

    /** Halfway through the team's own table, so a shot from there is in range. */
    private static final double MIDDLE = (ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS[0][0]
        + ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS[ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS.length - 1][0]) / 2.0;

    /** The same for driving sideways, which moves the aim up to 3.4 m. A short table needs a place closer to its start. */
    private static final double SIDEWAYS = Math.min(MIDDLE, Math.sqrt(Math.max(MIDDLE * MIDDLE / 4.0, Math.pow(
        ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS[ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS.length - 1][0], 2) - 3.4 * 3.4)));

    private static double flywheelFactor; // 1.0 = exactly the asked speed
    private static double turretErrorDeg;
    private static String silent; // the motor that does not answer; its last numbers stay
    private static double turretExtraDegPerSec;
    private static double turretMaxDegPerSec;

    private static boolean shippedTurret; // instead of the perfect one

    private static String held = ""; // why the last held loop did not feed

    private static Swerve swerve;
    private static Turret turret;
    private static Shooter shooter;
    private static Indexer indexer;
    private static Superstructure superstructure;

    @BeforeAll
    static void build() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        TurretIO turretIO = new TurretIO() {
            private final ShippedTurret real = new ShippedTurret();
            private double angle;
            private double velocity;

            @Override
            public void setAngle(double degrees, double velocityRps) {
                real.run(degrees, velocityRps);
                if (shippedTurret) {
                    angle = real.sim.getAngularPositionRotations() * 360.0;
                    velocity = real.sim.getAngularVelocityRPM() * 6.0;
                    return;
                }
                velocity = Math.max(-turretMaxDegPerSec,
                    Math.min(turretMaxDegPerSec, (degrees - angle) / Constants.LOOP_PERIOD_SECS));
                angle += velocity * Constants.LOOP_PERIOD_SECS;
            }

            @Override
            public void updateInputs(TurretIOInputs in) {
                in.connected = !silent.equals("turret");
                in.positionDeg = angle + turretErrorDeg;
                in.velocityDegPerSec = velocity + turretExtraDegPerSec;
            }
        };
        FakeMechanisms robot = new FakeMechanisms(turretIO, new ShooterIO() {
            private double top;
            private double bottom;

            @Override
            public void setVelocity(double topRps, double bottomRps) {
                top = topRps;
                bottom = bottomRps;
            }

            @Override
            public void updateInputs(ShooterIOInputs in) {
                in.topConnected = !silent.equals("top");
                in.bottomConnected = !silent.equals("bottom");
                in.topRps = top * flywheelFactor;
                in.bottomRps = bottom * flywheelFactor;
            }
        });
        swerve = robot.swerve;
        turret = robot.turret;
        FakeMechanisms.setTravel(turret, -180.0, 180.0);
        shooter = robot.shooter;
        indexer = robot.indexer;
        superstructure = robot.superstructure;
        superstructure.setState(SuperState.SHOOT);
    }

    /**
     * The turret as the template ships it, and the position loop that a motor controller runs
     * every millisecond. The numbers are typed here and not read from Constants, because this
     * tests the shot gate and must not fail while a team is still tuning its own turret.
     */
    private static final class ShippedTurret {
        private static final double GEAR_RATIO = 20.0;
        private static final double kP = 20.0;
        private static final double kD = 0.2;
        private static final double kV = 2.4;
        private static final double STATOR_LIMIT = 40.0;
        private final DCMotor motor = DCMotor.getKrakenX60(1);
        private final DCMotorSim sim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(motor, 0.02, GEAR_RATIO), motor);

        void run(double degrees, double velocityRps) {
            for (int ms = 0; ms < Math.round(Constants.LOOP_PERIOD_SECS * 1000); ms++) {
                double rps = sim.getAngularVelocityRPM() / 60.0;
                double volts = kP * (degrees / 360.0 - sim.getAngularPositionRotations())
                    - kD * rps + (kV + kD) * velocityRps; // as TurretIOTalonFX.setAngle sends it
                double turning = sim.getAngularVelocityRadPerSec() * GEAR_RATIO / motor.KvRadPerSecPerVolt;
                double most = STATOR_LIMIT * motor.rOhms;
                volts = Math.max(turning - most, Math.min(turning + most, volts));
                sim.setInputVoltage(Math.max(-12.0, Math.min(12.0, volts)));
                sim.update(0.001);
            }
        }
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
        shippedTurret = false;
        silent = "";
        turretErrorDeg = 0.0;
        turretExtraDegPerSec = 0.0;
        turretMaxDegPerSec = 1200.0; // a bigger jump looks like a motor controller that lost its zero
        stand(MIDDLE, 180.0);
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

    /** A silent motor controller keeps its last numbers, and they still look right. */
    @Test
    void aMotorThatDoesNotAnswerHoldsThePiece() {
        for (String motor : new String[] {"top", "bottom", "turret"}) {
            silent = motor;
            feeds(2, new ChassisSpeeds());
            assertEquals(0, feeds(), motor);
            silent = "";
            feeds(10, new ChassisSpeeds());
            assertEquals(50, feeds(), motor + " answers again");
        }
    }

    /** The last numbers of a silent motor controller must not count when it answers again. */
    @Test
    void aWheelThatSlowedDownWhileSilentHasToBeAtSpeedAgain() {
        silent = "top";
        feeds(50, new ChassisSpeeds());
        silent = "";
        flywheelFactor = 0.8;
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
        stand(MIDDLE, 150.0);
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
            stand(SIDEWAYS, 180.0);
            feeds(40, new ChassisSpeeds(0.0, speed, 0.0)); // up to speed
            stand(SIDEWAYS, 180.0);
            feeds(10, new ChassisSpeeds(0.0, speed, 0.0)); // resetting the pose is a jump of the aim
            int fed = feeds(30, new ChassisSpeeds(0.0, speed, 0.0));
            assertTrue(fed >= 28, speed + " m/s sideways: fed in " + fed + " of 30 loops; " + held);
        }
        stand(MIDDLE, 180.0);
        feeds(50, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40)));
        int fed = feeds(50, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40)));
        assertTrue(fed >= 48, "turning at 40 degrees per second: fed in " + fed + " of 50 loops; " + held);

        for (double error : new double[] {-3.0, 3.0}) { // following, but beside the target
            turretErrorDeg = error;
            feeds(2, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40)));
            assertEquals(0, feeds(10, new ChassisSpeeds(0.0, 0.0, Math.toRadians(40))), error + " degrees off");
        }
    }

    /** The same with the turret that the template ships: a turret that lags behind must not block every shot. */
    @Test
    void theShippedTurretShootsWhileTheRobotDrivesOrTurns() {
        shippedTurret = true;
        stand(MIDDLE, 180.0);
        feeds(100, new ChassisSpeeds());
        assertEquals(50, feeds(), "standing still; " + held);
        for (double speed : new double[] {0.66, 1.16, 1.5, -1.0}) {
            stand(SIDEWAYS, 180.0);
            feeds(40, new ChassisSpeeds(0.0, speed, 0.0)); // up to speed
            stand(SIDEWAYS, 180.0);
            feeds(20, new ChassisSpeeds(0.0, speed, 0.0)); // resetting the pose is a jump of the aim
            int fed = feeds(30, new ChassisSpeeds(0.0, speed, 0.0));
            assertTrue(fed >= 28, speed + " m/s sideways: fed in " + fed + " of 30 loops; turret "
                + (turret.getTargetDegrees() - turret.getAngleDegrees()) + " degrees behind; " + held);
        }
        for (double turning : new double[] {40.0, -40.0}) {
            stand(MIDDLE, 180.0);
            feeds(50, new ChassisSpeeds(0.0, 0.0, Math.toRadians(turning)));
            int fed = feeds(30, new ChassisSpeeds(0.0, 0.0, Math.toRadians(turning)));
            assertTrue(fed >= 28, "turning at " + turning + " degrees per second: fed in " + fed + " of 30 loops; "
                + held);
        }
    }
}
