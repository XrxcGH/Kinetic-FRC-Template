package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;

/**
 * A motor controller or a gyro that loses power for a moment comes back counting
 * from zero, while the robot code runs on and remembers the old numbers.
 */
class ControllerRestartTest {

    /** What a mechanism's motor was told in the last loop. */
    private static String told = "";

    @BeforeAll
    static void start() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    private static void loop(Runnable periodic, int n) {
        for (int i = 0; i < n; i++) {
            SimHooks.stepTiming(Constants.LOOP_PERIOD_SECS);
            periodic.run();
        }
    }

    private static final class FakeElevator implements ElevatorIO {
        double leader;
        double follower;
        boolean connected = true;
        boolean followerConnected = true;
        boolean restarted;

        @Override
        public void updateInputs(ElevatorIOInputs in) {
            in.leaderConnected = connected;
            in.followerConnected = followerConnected;
            in.leaderRestarted = restarted;
            in.positionInches = leader;
            in.followerPositionInches = follower;
        }

        @Override public void setPosition(double inches) { told = "position"; }
        @Override public void setNeutral() { told = "neutral"; }
        @Override public void resetPosition(double inches) { both(inches); }

        void both(double inches) {
            leader = inches;
            follower = inches;
        }
    }

    @Test
    void theElevator() {
        FakeElevator io = new FakeElevator();
        Elevator elevator = new Elevator(io);
        Runnable periodic = elevator::periodic;
        for (int i = 0; i <= 40; i++) { // raise it to 20 inches
            io.both(i / 2.0);
            elevator.setPosition(20.0);
            loop(periodic, 1);
        }
        assertEquals("position", told);

        // The bus drops out, but the power stays: it knows where it is, and goes on.
        io.connected = false;
        loop(periodic, 25);
        io.connected = true;
        loop(periodic, 5);
        assertFalse(elevator.isZeroLost());
        assertEquals("position", told);

        // The controller restarts at 0.
        io.connected = false;
        loop(periodic, 25);
        io.connected = true;
        io.both(0.0);
        loop(periodic, 1);
        assertTrue(elevator.isZeroLost());
        elevator.setPosition(20.0);
        loop(periodic, 50);
        assertEquals("neutral", told, "it must not drive 20 inches too high");

        elevator.resetEncoder(); // code that found the hard stop
        elevator.setPosition(20.0);
        loop(periodic, 5);
        assertFalse(elevator.isZeroLost());
        assertEquals("position", told);

        // A small loss counts only when the controller says that it restarted.
        io.both(3.0);
        loop(periodic, 5);
        assertFalse(elevator.isZeroLost());
        io.both(0.0);
        io.restarted = true;
        loop(periodic, 1);
        assertTrue(elevator.isZeroLost());
        io.restarted = false;
        elevator.resetEncoder();

        // One side stays behind: stop, but not for a single late reading.
        elevator.setPosition(20.0);
        loop(periodic, 5);
        io.follower = 2.0;
        loop(periodic, 20);
        assertEquals("position", told, "a little apart is only a warning");
        assertFalse(elevator.sidesInSync());
        io.follower = 5.0;
        loop(periodic, 1);
        assertEquals("position", told);
        loop(periodic, 20);
        assertEquals("neutral", told);
        assertFalse(elevator.sidesInSync());

        // A follower that does not answer is a connection fault, not a slipped belt.
        io.followerConnected = false;
        loop(periodic, 1);
        assertFalse(elevator.isConnected());
        assertTrue(elevator.sidesInSync());
    }

    private static double at;

    /** Moves to {@code there} in small steps, then the controller restarts at 0. */
    private static void restartAt(double there, Runnable command, Runnable periodic) {
        for (int i = 0; i <= 20; i++) {
            at = there * i / 20.0;
            command.run();
            loop(periodic, 1);
        }
        assertEquals("position", told);
        at = 0.0;
        command.run();
        loop(periodic, 1);
        command.run();
        loop(periodic, 1);
        assertEquals("neutral", told);
    }

    @Test
    void everyOtherMechanism() {
        Arm arm = new Arm(new ArmIO() {
            @Override public void updateInputs(ArmIOInputs in) { in.connected = true; in.positionDeg = at; }
            @Override public void setAngle(double degrees) { told = "position"; }
            @Override public void setNeutral() { told = "neutral"; }
        });
        restartAt(80.0, () -> arm.setAngle(80.0), arm::periodic);

        Wrist wrist = new Wrist(new WristIO() {
            @Override public void updateInputs(WristIOInputs in) { in.connected = true; in.positionDeg = at; }
            @Override public void setAngle(double degrees) { told = "position"; }
            @Override public void setNeutral() { told = "neutral"; }
        });
        restartAt(60.0, () -> wrist.setAngle(60.0), wrist::periodic);

        Turret turret = new Turret(new TurretIO() {
            @Override public void updateInputs(TurretIOInputs in) { in.connected = true; in.positionDeg = at; }
            @Override public void setAngle(double degrees, double velocityRps) { told = "position"; }
            @Override public void setNeutral() { told = "neutral"; }
        });
        restartAt(120.0, () -> turret.setAngle(120.0), turret::periodic);

        Climber climber = new Climber(new ClimberIO() {
            @Override public void updateInputs(ClimberIOInputs in) { in.connected = true; in.positionRotations = at; }
            @Override public void setPosition(double rotations) { told = "position"; }
            @Override public void setNeutral() { told = "neutral"; }
        });
        restartAt(15.0, () -> climber.setPosition(15.0), climber::periodic);

        Intake intake = new Intake(new IntakeIO() {
            @Override public void updateInputs(IntakeIOInputs in) { in.pivotConnected = true; in.pivotPositionDeg = at; }
            @Override public void setPivotAngle(double degrees) { told = "position"; }
            @Override public void setPivotNeutral() { told = "neutral"; }
        });
        restartAt(90.0, () -> intake.setPivotAngle(90.0), intake::periodic);
    }

    /** A gyro whose yaw the test sets. The wheels stand still. */
    private static final class FakeGyro implements GyroIO {
        boolean connected = true;
        boolean restarted;
        double yawDeg;

        @Override
        public void updateInputs(GyroIOInputs in) {
            in.connected = connected;
            in.restarted = restarted;
            in.yawPosition = Rotation2d.fromDegrees(yawDeg);
            in.odometryYawPositions = new Rotation2d[] {in.yawPosition};
            in.odometryYawTimestamps = new double[] {0.0};
        }
    }

    private static double headingDeg(Swerve swerve) { return swerve.getPose().getRotation().getDegrees(); }

    @Test
    void theGyro() {
        FakeGyro gyro = new FakeGyro();
        Swerve swerve = new Swerve(gyro, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        Runnable periodic = swerve::periodic;
        gyro.yawDeg = 30.0;
        loop(periodic, 3);
        assertEquals(30.0, headingDeg(swerve), 0.1, "the first answer is used as it is");
        swerve.resetPose(new Pose2d());
        while (gyro.yawDeg < 120.0) {
            gyro.yawDeg += 1.0;
            loop(periodic, 1);
        }
        assertEquals(90.0, headingDeg(swerve), 0.1);
        assertEquals("", swerve.gyroWarning());

        // Gone for a second, and back with its angle, 4 degrees from what the wheels saw.
        gyro.connected = false;
        loop(periodic, 50);
        assertEquals(90.0, headingDeg(swerve), 0.1);
        gyro.connected = true;
        gyro.yawDeg = 124.0;
        loop(periodic, 3);
        assertEquals(94.0, headingDeg(swerve), 0.1, "it knows better than the wheels");
        assertTrue(swerve.gyroWarning().contains("old angle"));
        swerve.zeroHeading();
        assertEquals("", swerve.gyroWarning(), "zeroing the heading takes the warning away");

        // The heading is set while the gyro is gone: that must not be undone.
        gyro.connected = false;
        loop(periodic, 10);
        swerve.resetPose(new Pose2d(3, 3, Rotation2d.fromDegrees(50)));
        gyro.connected = true;
        loop(periodic, 3);
        assertEquals(50.0, headingDeg(swerve), 0.1);

        // Back at 0, because it lost power.
        gyro.connected = false;
        loop(periodic, 10);
        gyro.connected = true;
        gyro.yawDeg = 0.0;
        loop(periodic, 3);
        assertEquals(50.0, headingDeg(swerve), 0.1, "forward must not turn");
        assertTrue(swerve.gyroWarning().contains("zero the heading"));
        gyro.yawDeg = 5.0;
        loop(periodic, 2);
        assertEquals(55.0, headingDeg(swerve), 0.1, "and it is used again");

        // It restarts so fast that no loop saw it gone, near its old angle.
        swerve.zeroHeading();
        double before = headingDeg(swerve);
        gyro.yawDeg = 0.0;
        gyro.restarted = true;
        loop(periodic, 1);
        gyro.restarted = false;
        loop(periodic, 3);
        assertEquals(before, headingDeg(swerve), 0.1);
        assertTrue(swerve.gyroWarning().contains("zero the heading"));
    }

    /** A drive controller that restarts must not move the pose. */
    @Test
    void aDriveMotor() {
        double[] lost = {0.0};
        ModuleIOSim spoiled = new ModuleIOSim() {
            @Override
            public void updateInputs(ModuleIOInputs inputs) {
                super.updateInputs(inputs);
                inputs.drivePositionRad -= lost[0];
                for (int i = 0; i < inputs.odometryDrivePositionsRad.length; i++) {
                    inputs.odometryDrivePositionsRad[i] -= lost[0];
                }
            }
        };
        Swerve swerve = new Swerve(new GyroIO() {}, spoiled, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        swerve.resetPose(new Pose2d());
        Runnable drive = () -> {
            swerve.runVelocity(new ChassisSpeeds(2.0, 0.0, 0.0));
            swerve.periodic();
        };
        loop(drive, 125);
        double before = swerve.getPose().getX();
        assertTrue(before > 4.0, "it drove " + before);
        lost[0] = 80.0; // radians, about 4 m
        loop(drive, 1);
        assertEquals(before + 0.04, swerve.getPose().getX(), 0.05);
        loop(drive, 50);
        assertEquals(before + 2.04, swerve.getPose().getX(), 0.1, "it counts on from there");
        assertEquals(0.0, swerve.getPose().getY(), 0.05);
        assertEquals(0.0, headingDeg(swerve), 1.0);
        swerve.resetPose(new Pose2d(1, 1, Rotation2d.kZero));
        loop(drive, 1);
        assertEquals(1.04, swerve.getPose().getX(), 0.05);
    }
}
