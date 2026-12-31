package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Random;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.vision.Vision;

/**
 * A drive motor restarts, its wrong count comes first, and its report comes later. The same drive
 * runs twice, once with the report on time and once with it late, and must end at the same pose.
 */
class LateDriveReportTest {

    private static final double LOOP = Constants.LOOP_PERIOD_SECS;
    private static final int MOST_LATE = 25;

    private static int samples = 1; // of each wheel in one loop
    private static int gyroSamples = 1;

    /** A wheel that rolls and steers as it is told. */
    private static final class Wheel implements ModuleIO {
        boolean connected = true;
        boolean restarted; // in the next loop only
        int silentSamples; // the first ones of the next loop still come without an answer
        double zero;
        double position;
        private double velocity;
        private double said;
        private Rotation2d angle = new Rotation2d();
        private Rotation2d saidAngle = new Rotation2d();

        @Override
        public void updateInputs(ModuleIOInputs in) {
            in.odometryTimestamps = new double[samples];
            in.odometryDrivePositionsRad = new double[samples];
            in.odometryTurnPositions = new Rotation2d[samples];
            for (int i = 0; i < samples; i++) {
                position += velocity * LOOP / samples;
                if (connected && i >= silentSamples) {
                    said = position - zero;
                    saidAngle = angle;
                }
                in.odometryTimestamps[i] = Timer.getTimestamp() - LOOP * (samples - 1 - i) / samples;
                in.odometryDrivePositionsRad[i] = said;
                in.odometryTurnPositions[i] = saidAngle;
            }
            in.driveConnected = in.turnConnected = in.turnEncoderConnected = connected;
            silentSamples = 0;
            in.driveRestarted = restarted;
            restarted = false;
            in.drivePositionRad = said;
            in.driveVelocityRadPerSec = connected ? velocity : 0.0;
            in.turnPosition = in.turnAbsolutePosition = saidAngle;
        }

        void restart() {
            connected = true;
            zero = position;
        }

        @Override public void setDriveVelocity(double radPerSec, double volts) { velocity = radPerSec; }
        @Override public void setDriveOpenLoop(double volts) { velocity = 0.0; }
        @Override public void setTurnPosition(Rotation2d rotation) { angle = rotation; }
    }

    private static final class Gyro implements GyroIO {
        boolean connected = true;
        boolean restarted; // in the next loop only
        double facing; // degrees
        double zero;
        private double before;

        @Override
        public void updateInputs(GyroIOInputs in) {
            int n = connected ? gyroSamples : 0;
            in.connected = connected;
            in.restarted = restarted;
            restarted = false;
            in.yawPosition = Rotation2d.fromDegrees(facing - zero);
            in.odometryYawPositions = new Rotation2d[n];
            in.odometryYawTimestamps = new double[n];
            for (int i = 0; i < n; i++) {
                in.odometryYawPositions[i] = Rotation2d.fromDegrees(before + (facing - before) * (i + 1) / n - zero);
            }
            before = facing;
        }

        void restart() {
            connected = true;
            zero = facing;
        }
    }

    private Wheel[] wheels;
    private Gyro gyro;
    private Swerve swerve;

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

    /** A new robot. The gyro's own angle is not the heading, as on most days. */
    private void build(boolean withGyro) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        wheels = new Wheel[] {new Wheel(), new Wheel(), new Wheel(), new Wheel()};
        gyro = new Gyro();
        gyro.connected = withGyro;
        gyro.zero = -60.0;
        swerve = new Swerve(gyro, wheels[0], wheels[1], wheels[2], wheels[3]);
        // Not 0: then the kinematics, which all robots here share, would steer as at the end of the last test.
        drive(new ChassisSpeeds(0.001, 0.0, 0.0), 3);
        swerve.resetPose(new Pose2d());
    }

    private void drive(ChassisSpeeds speeds, int loops) {
        for (int i = 0; i < loops; i++) {
            swerve.runVelocity(speeds);
            gyro.facing += Math.toDegrees(speeds.omegaRadiansPerSecond) * LOOP;
            SimHooks.stepTiming(LOOP);
            swerve.periodic();
        }
    }

    private void seeTag(Pose2d robot, double age, double positionTrust, double headingTrust) {
        swerve.addVisionMeasurement(robot, Timer.getTimestamp() - age,
            VecBuilder.fill(positionTrust, positionTrust, headingTrust));
    }

    private static void assertSamePose(Pose2d expected, Pose2d is, double meters, String what) {
        assertEquals(0.0, expected.getTranslation().getDistance(is.getTranslation()), meters, what + ", meters");
        assertEquals(0.0, expected.getRotation().minus(is.getRotation()).getDegrees(), 1.0, what + ", degrees");
    }

    /** One random drive. Everything comes from the seed, so it can run twice. */
    private Pose2d[] randomDrive(int seed, boolean withGyro, boolean reportsOnTime) {
        Random random = new Random(seed);
        int first = 50 + random.nextInt(50); // the first loop in which something loses power
        int[] off = new int[4];
        int[] back = new int[4];
        int[] report = new int[4];
        int motors = 1 + random.nextInt(4);
        for (int m = 0; m < motors; m++) {
            off[m] = first + random.nextInt(25);
            back[m] = off[m] + 10 + random.nextInt(60);
            int late = 1 + random.nextInt(MOST_LATE);
            report[m] = back[m] + (reportsOnTime ? 0 : late);
        }
        int gyroOff = first + random.nextInt(10);
        int gyroBack = gyroOff + 5 + random.nextInt(60);
        int gyroReport = gyroBack + random.nextInt(6);
        int from = Arrays.stream(back).limit(motors).min().orElseThrow();
        int to = Arrays.stream(back).limit(motors).max().orElseThrow() + MOST_LATE;
        int[] action = random.ints(3, from, to).toArray();
        int[] kind = random.ints(3, 0, 3).toArray();
        double[] part = random.doubles(3, 0.2, 1.0).toArray();

        build(withGyro);
        // Where the robot would be if no motor ever lost power, for what the tags see.
        ChassisSpeeds speeds = new ChassisSpeeds(1.0 + 2.0 * random.nextDouble(), 0.0, 0.0);
        Pose2d real = new Pose2d();
        for (int i = 0; i < to + 40; i++) {
            if (i >= first - 20 && i % 12 == 0) {
                speeds = new ChassisSpeeds(5.0 * random.nextDouble() - 2.5, 5.0 * random.nextDouble() - 2.5,
                    Math.toRadians(600.0 * random.nextDouble() - 300.0));
            }
            for (int m = 0; m < motors; m++) {
                if (i == off[m]) {
                    wheels[m].connected = false;
                } else if (i == back[m]) {
                    wheels[m].restart();
                }
                wheels[m].restarted = i == report[m];
            }
            if (withGyro) {
                if (i == gyroOff) {
                    gyro.connected = false;
                } else if (i == gyroBack) {
                    gyro.restart();
                }
                gyro.restarted = i == gyroReport;
            }
            drive(speeds, 1);
            real = real.exp(speeds.toTwist2d(LOOP));
            for (int a = 0; a < action.length; a++) {
                if (action[a] != i) {
                    continue;
                }
                switch (kind[a]) {
                    case 0: swerve.zeroHeading(); break;
                    case 1:
                        swerve.shiftPose(real.getTranslation().minus(swerve.getPose().getTranslation()).times(part[a]),
                            part[a]);
                        break;
                    default: seeTag(real, 0.0, part[a], Swerve.IGNORED_HEADING);
                }
            }
        }
        return new Pose2d[] {swerve.getPose(), swerve.getOdometryOnlyPose()};
    }

    /** Several motors and the gyro restart in any order, and the driver and the tags do things meanwhile. */
    @Test
    void theSameDriveEndsAtTheSamePose() {
        for (boolean withGyro : new boolean[] {true, false}) {
            for (int seed = 0; seed < 300; seed++) {
                Pose2d[] onTime = randomDrive(seed, withGyro, true);
                Pose2d[] late = randomDrive(seed, withGyro, false);
                String what = "seed " + seed + ", with a gyro: " + withGyro;
                assertSamePose(onTime[0], late[0], 0.1, what);
                assertSamePose(onTime[1], late[1], 0.1, what + ", the pose of the wheels alone");
            }
        }
    }

    /** The heading jumps back in the loop in which the wrong count comes, before the pose has seen it. */
    @Test
    void theCountComesInTheLoopOfTheGyrosReport() {
        Pose2d[] ends = new Pose2d[2];
        for (int late = 0; late < 2; late++) {
            build(true);
            drive(new ChassisSpeeds(2.0, 0.0, 0.0), 75);
            wheels[0].connected = gyro.connected = false;
            drive(new ChassisSpeeds(), 25);
            gyro.restart();
            drive(new ChassisSpeeds(), 3);
            wheels[0].restart();
            gyro.restarted = true;
            wheels[0].restarted = late == 0;
            drive(new ChassisSpeeds(1.0, 0.0, 0.0), 10);
            wheels[0].restarted = late == 1;
            drive(new ChassisSpeeds(1.0, 0.0, 0.0), 10);
            ends[late] = swerve.getPose();
        }
        assertSamePose(ends[0], ends[1], 0.02, "");
    }

    /** Drives 3 m, and then drive motor 0 comes back with a wrong count while the robot stands. */
    private void wrongCount(boolean withGyro) {
        build(withGyro);
        drive(new ChassisSpeeds(2.0, 0.0, 0.0), 75);
        drive(new ChassisSpeeds(), 5);
        wheels[0].connected = false;
        drive(new ChassisSpeeds(), 50);
        wheels[0].restart();
    }

    /** A camera frame needs time. One from before the wrong count did not see it, so it repaired nothing. */
    @Test
    void aFrameFromBeforeTheStepRepairsNothing() {
        for (boolean withGyro : new boolean[] {true, false}) {
            for (int age : new int[] {0, 2, 4}) { // loops
                Pose2d[] ends = new Pose2d[2];
                for (int late = 0; late < 2; late++) {
                    wrongCount(withGyro);
                    Pose2d real = swerve.getPose();
                    wheels[0].restarted = late == 0;
                    drive(new ChassisSpeeds(), 1);
                    seeTag(real, age * LOOP, 0.2, withGyro ? Swerve.IGNORED_HEADING : 0.2);
                    drive(new ChassisSpeeds(), 11);
                    wheels[0].restarted = late == 1;
                    drive(new ChassisSpeeds(), 5);
                    ends[late] = swerve.getPose();
                }
                assertSamePose(ends[0], ends[1], 0.02, age + " loops old, with a gyro: " + withGyro);
            }
        }
    }

    /** Without a gyro a wrong count also turns the heading, and the tags turn a part of it back. */
    @Test
    void theHeadingThatTheTagsRepairedIsNotRepairedTwice() {
        wrongCount(false);
        drive(new ChassisSpeeds(), 1);
        assertTrue(Math.abs(swerve.getRotation().getDegrees()) > 20.0, "the count turned it: " + swerve.getPose());
        for (int i = 0; i < 3; i++) {
            seeTag(new Pose2d(swerve.getPose().getTranslation(), Rotation2d.kZero), 0.0, 1e6, 0.1);
        }
        drive(new ChassisSpeeds(), 5);
        wheels[0].restarted = true;
        drive(new ChassisSpeeds(), 1);
        assertEquals(0.0, swerve.getRotation().getDegrees(), 1.0);
    }

    /** A gyro of your own may give one sample per loop, and a Kraken several. The rest comes in the next loop. */
    @Test
    void aWrongCountInASampleThatWaitsIsFoundToo() {
        samples = 3;
        try {
            wrongCount(true);
            wheels[0].silentSamples = 1;
            Pose2d real = swerve.getPose();
            drive(new ChassisSpeeds(), 3);
            assertTrue(swerve.getPose().getTranslation().getDistance(real.getTranslation()) > 0.3, "the count moved it");
            wheels[0].restarted = true;
            drive(new ChassisSpeeds(), 1);
            assertSamePose(real, swerve.getPose(), 0.02, "");
        } finally {
            samples = 1;
        }
    }

    private static long warningsAboutADriveMotor() {
        SmartDashboard.updateValues();
        return Arrays.stream(NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Alerts/warnings")
            .getStringArray(new String[0])).filter(text -> text.contains("the drive encoder jumped")).count();
    }

    @Test
    void theDriveTeamIsToldAboutALateReport() {
        long before = warningsAboutADriveMotor(); // the robots of the other tests
        wrongCount(true);
        drive(new ChassisSpeeds(), 5);
        assertEquals(before, warningsAboutADriveMotor(), "nobody knows it yet");
        wheels[0].restarted = true;
        drive(new ChassisSpeeds(), 1);
        assertEquals(before + 1, warningsAboutADriveMotor());
    }

    /** The tags disputed the wrong pose. After the report the pose is right, and must not go on to the tags. */
    @Test
    void inAutonomousTheEasingEndsWithTheReport() {
        for (int report : new int[] {12, 20, 24}) {
            wrongCount(true);
            Pose2d real = swerve.getPose();
            DriverStationSim.setAutonomous(true);
            DriverStationSim.notifyNewData();
            var camera = new RobotHarness.FakeCamera();
            camera.tags = 2;
            Vision vision = new Vision(swerve, camera);
            boolean eased = false;
            double wrong = 0.0;
            for (int i = 0; i < 200; i++) {
                wheels[0].restarted = i == report;
                camera.seen = () -> real;
                if (i >= report - 1) {
                    camera.seen = () -> null; // the tags go out of view just before the report
                }
                Pose2d before = swerve.getPose();
                drive(new ChassisSpeeds(), 1);
                vision.periodic();
                eased |= i > 0 && i < report && !before.equals(swerve.getPose());
                wrong = Math.max(wrong, before.getTranslation().getDistance(real.getTranslation()));
                if (i >= report) {
                    assertSamePose(real, swerve.getPose(), 0.05, "report in loop " + report + ", loop " + i);
                }
            }
            assertTrue(eased || report == 12 || wrong > Constants.VisionConstants.MAX_AUTO_CORRECTION_METERS, // then nothing eases it
                "the pose was on its way to the tags");
        }
    }
}