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
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.Swerve;

/** What the drivetrain sends to its motors, looked at through fake modules and a fake gyro. */
class SwerveOutputTest {

    /** Remembers the last command. The wheel is always already at its angle. */
    private static final class FakeModule implements ModuleIO {
        double wheelRadPerSec;
        Rotation2d angle = Rotation2d.kZero;
        boolean neutral;
        String problem = "";

        @Override
        public void updateInputs(ModuleIOInputs in) {
            in.driveConnected = in.turnConnected = in.turnEncoderConnected = true;
            in.turnPosition = angle;
            in.problem = problem;
            in.odometryTimestamps = new double[] {Timer.getTimestamp()};
            in.odometryDrivePositionsRad = new double[] {0.0};
            in.odometryTurnPositions = new Rotation2d[] {angle};
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec, double feedforwardVolts) {
            wheelRadPerSec = velocityRadPerSec;
            neutral = false;
        }

        @Override
        public void setDriveOpenLoop(double volts) {
            wheelRadPerSec = 0.0;
            neutral = volts == 0.0;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) { angle = rotation; }
    }

    private static final FakeModule[] MODULES = {
        new FakeModule(), new FakeModule(), new FakeModule(), new FakeModule()};
    private static Rotation2d yaw = Rotation2d.kZero;
    private static Swerve swerve;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        swerve = new Swerve(new GyroIO() {
            @Override
            public void updateInputs(GyroIOInputs in) {
                in.connected = true;
                in.yawPosition = yaw;
                in.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
                in.odometryYawPositions = new Rotation2d[] {yaw};
            }
        }, MODULES[0], MODULES[1], MODULES[2], MODULES[3]);
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
    }

    @BeforeEach
    void reset() {
        yaw = Rotation2d.kZero;
        for (FakeModule m : MODULES) {
            m.problem = "";
        }
        swerve.periodic();
        swerve.resetPose(new Pose2d());
    }

    private static double metersPerSec(FakeModule m) {
        return Math.abs(m.wheelRadPerSec) * Resolved.Swerve.wheelRadiusMeters();
    }

    /** Full speed forward and a full turn at once is more than the wheels can do: all slow down together. */
    @Test
    void noWheelIsAskedForMoreThanItsTopSpeed() {
        double max = Resolved.Swerve.maxLinearSpeedMps();
        for (int loop = 0; loop < 3; loop++) { // the wheels are at their angles from the second loop on
            swerve.runVelocity(new ChassisSpeeds(max, 0.0, Resolved.Swerve.maxAngularSpeedRadPerSec()));
            swerve.periodic();
        }
        double fastest = 0.0;
        double slowest = max;
        for (FakeModule m : MODULES) {
            fastest = Math.max(fastest, metersPerSec(m));
            slowest = Math.min(slowest, metersPerSec(m));
        }
        assertEquals(max, fastest, 0.01, "the fastest wheel runs at the top speed");
        assertTrue(slowest < 0.9 * max, "and the wheels on the inside of the turn stay slower: " + slowest);
    }

    /** The log must show what the wheels were really told. */
    @Test
    void theXLockIsLogged() throws Exception {
        swerve.runVelocity(new ChassisSpeeds(2.0, 0.0, 0.0));
        swerve.stopWithX();
        for (String name : new String[] {"moduleSetpoints", "moduleSetpointsOptimized"}) {
            var field = Swerve.class.getDeclaredField(name);
            field.setAccessible(true);
            var states = (SwerveModuleState[]) field.get(swerve);
            for (int i = 0; i < 4; i++) {
                assertEquals(0.0, states[i].speedMetersPerSecond, 1e-9, name);
                Rotation2d fromCenter = SwerveConstants.MODULE_TRANSLATIONS[i].getAngle();
                assertEquals(0.0, states[i].angle.minus(fromCenter).getSin(), 0.01, name + " is an X");
            }
        }
    }

    /** A gyro counts up counterclockwise, like the field's angles. */
    @Test
    void aCounterclockwiseTurnRaisesTheHeading() {
        yaw = Rotation2d.fromDegrees(30);
        swerve.periodic();
        assertEquals(30.0, swerve.getRotation().getDegrees(), 0.01);
    }

    /** Zeroing keeps an offset in the code, so it works even if the gyro never hears about it. */
    @Test
    void zeroHeadingHoldsWithoutTellingTheGyro() {
        yaw = Rotation2d.fromDegrees(30);
        swerve.periodic();
        swerve.zeroHeading();
        swerve.periodic();
        double zero = swerve.getRotation().getDegrees();
        assertEquals(0.0, zero, 0.01);
        yaw = Rotation2d.fromDegrees(40);
        swerve.periodic();
        assertEquals(10.0, swerve.getRotation().getDegrees(), 0.01);
    }

    /** One device that did not take its settings stops all four wheels until it has. */
    @Test
    void aModuleThatIsNotSetUpRefusesTheWholeDrive() {
        MODULES[2].problem = "CANcoder 10 did not take its settings (the encoder offset)";
        swerve.periodic();
        assertTrue(swerve.isDriveRefused());
        assertTrue(swerve.getCalibrationRefusal().contains("BACK_LEFT: CANcoder 10"), swerve.getCalibrationRefusal());
        swerve.runVelocity(new ChassisSpeeds(1.0, 0.0, 0.0));
        for (FakeModule m : MODULES) {
            assertTrue(m.neutral);
        }

        MODULES[2].problem = "";
        swerve.periodic();
        assertFalse(swerve.isDriveRefused());
        assertEquals("", swerve.getCalibrationRefusal());
        for (int loop = 0; loop < 2; loop++) { // first the wheels turn to their angles, then they drive
            swerve.runVelocity(new ChassisSpeeds(1.0, 0.0, 0.0));
            swerve.periodic();
        }
        for (FakeModule m : MODULES) {
            assertEquals(1.0, metersPerSec(m), 0.01);
        }
    }
}
