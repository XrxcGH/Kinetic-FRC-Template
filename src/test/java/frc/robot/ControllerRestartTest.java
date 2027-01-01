package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Resolved;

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
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.util.RestartFlag;
import frc.robot.util.ZeroWatch;

/**
 * A motor controller or a gyro that loses power for a moment comes back counting
 * from zero, while the robot code runs on and remembers the old numbers.
 */
class ControllerRestartTest {

    /** What a mechanism's motor was told in the last loop. */
    private static String told = "";

    private static void start() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
    }

    @AfterAll
    static void close() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    private static double loopSec = Constants.LOOP_PERIOD_SECS;

    private static void loop(Runnable periodic, int n) {
        for (int i = 0; i < n; i++) {
            SimHooks.stepTiming(loopSec);
            periodic.run();
        }
    }

    private static final class FakeElevator implements ElevatorIO {
        double leader;
        double follower;
        boolean connected = true;
        boolean followerConnected = true;
        boolean restarted;
        boolean followerRestarted;
        boolean noZeroAtBoot;

        @Override
        public void updateInputs(ElevatorIOInputs in) {
            in.followerRestarted = followerRestarted;
            in.noZeroAtBoot = noZeroAtBoot;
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

    private static FakeElevator io;
    private static Elevator elevator;
    private static FakeMechanisms mechanisms;
    private static Swerve swerve;
    private static final FakeGyro gyro = new FakeGyro();
    private static final FakeModule[] wheels = {new FakeModule(), new FakeModule(), new FakeModule(), new FakeModule()};

    @BeforeAll
    static void build() {
        start();
        io = new FakeElevator();
        elevator = new Elevator(io);
        mechanisms = new FakeMechanisms();
        swerve = new Swerve(gyro, wheels[0], wheels[1], wheels[2], wheels[3]);
        swerve.resetPose(new Pose2d());
    }

    private static void enable(boolean on) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(on);
        DriverStationSim.notifyNewData();
    }

    /** Everything answers again, the elevator is down, and the robot stands still. */
    @BeforeEach
    void repair() {
        loopSec = Constants.LOOP_PERIOD_SECS;
        enable(false);
        io.connected = io.followerConnected = true;
        io.restarted = io.noZeroAtBoot = false;
        elevator.resetEncoder();
        loop(elevator::periodic, 30);
        gyro.connected = true;
        gyro.restarted = false;
        gyro.yawDeg = 45.0; // the tests run in any order, and a gyro near 0 looks like one that restarted
        for (FakeModule wheel : wheels) {
            wheel.connected = true;
            wheel.stale = wheel.restarted = false;
        }
        drive(0.5, 0.0, 10); // the wheels point forward again, wherever the last test left them
        drive(0.0, 0.0, 50);
        swerve.zeroHeading();
        enable(true);
        loop(swerve::periodic, 1);
    }

    private static void raiseTo(double inches) {
        double from = io.leader;
        for (int i = 1; i <= 40; i++) {
            io.both(from + (inches - from) * i / 40.0);
            elevator.setPosition(inches);
            loop(elevator::periodic, 1);
        }
    }

    /** 15 percent of the travel: too little to be impossible, so the report has to do it. */
    @Test
    void aSmallLossIsFoundInWhateverOrderTheNewsArrives() {
        for (String order : new String[] {"report first", "report during the gap", "position first"}) {
            repair();
            raiseTo(0.15 * ElevatorConstants.MAX_POSITION);
            if (order.equals("report during the gap")) {
                io.connected = false;
                loop(elevator::periodic, 5);
            }
            if (order.equals("position first")) {
                io.both(0.0);
                loop(elevator::periodic, 3);
                assertFalse(elevator.isZeroLost(), order);
            }
            io.restarted = true;
            loop(elevator::periodic, 1);
            io.restarted = false;
            if (!order.equals("position first")) {
                loop(elevator::periodic, 4);
                assertFalse(elevator.isZeroLost(), order + ": the position is still the old one");
                io.connected = true;
                io.both(0.0);
                loop(elevator::periodic, 2);
            }
            assertTrue(elevator.isZeroLost(), order);
        }
    }

    /** The report may belong to a controller that kept its position after all. */
    @Test
    void aReportWithoutAWrongPositionChangesNothing() {
        raiseTo(0.15 * ElevatorConstants.MAX_POSITION);
        io.restarted = true;
        loop(elevator::periodic, 1);
        io.restarted = false;
        raiseTo(0.95 * ElevatorConstants.MAX_POSITION); // fast: 2 percent of the travel per loop, right after the report
        assertFalse(elevator.isZeroLost());
    }

    /** REV keeps the flag up after every start of the robot, and until it is cleared. */
    @Test
    void aFlagThatStaysUpIsOneReport() {
        RestartFlag flag = new RestartFlag();
        assertFalse(flag.goesUp(true), "from the start of the robot");
        assertFalse(flag.goesUp(true));
        assertFalse(flag.goesUp(false));
        assertTrue(flag.goesUp(true), "a real restart");
        assertFalse(flag.goesUp(true), "not cleared yet");
        assertFalse(flag.goesUp(false));
    }

    @Test
    void aMechanismWithoutAZeroAtBootStaysOff() {
        ZeroWatch zero = new ZeroWatch("test mechanism");
        zero.update(false, false, true, 0.0, 0.0, 40.0, Timer.getTimestamp());
        assertTrue(zero.isLost(), "before it answers");
        zero.update(true, false, true, 0.0, 0.0, 40.0, Timer.getTimestamp());
        assertTrue(zero.isLost(), "it counts from 0 wherever it stands");
        zero.zeroed();
        zero.update(true, false, true, 0.0, 0.0, 40.0, Timer.getTimestamp());
        assertFalse(zero.isLost(), "code that found the hard stop knows better");

        io.noZeroAtBoot = true;
        loop(elevator::periodic, 1);
        // resetEncoder in repair() has set the zero on purpose, so this one may move.
        assertFalse(elevator.isZeroLost());
    }

    @Test
    void anElevatorWithSidesApartStaysStoppedUntilDisabled() {
        raiseTo(20.0);
        io.follower = 15.0;
        loop(elevator::periodic, 20);
        assertEquals("neutral", told);
        io.follower = 20.0;
        loop(elevator::periodic, 20);
        assertEquals("neutral", told, "it must not start again by itself");
        assertTrue(elevator.sidesInSync());
        assertTrue(elevator.isStoppedForSides(), "and the dashboard has to know that");
        enable(false);
        loop(elevator::periodic, 1);
        enable(true);
        loop(elevator::periodic, 1);
        assertEquals("position", told);
        assertFalse(elevator.isStoppedForSides());
    }

    /** Its count stays wrong by the whole height, so disabling does not help. The drive team must hear what does. */
    @Test
    void aFollowerThatRestartsWhileRaisedStopsTheElevatorAndIsNamed() {
        raiseTo(20.0);
        assertFalse(elevator.followerForgotItsHeight());
        io.followerRestarted = true;
        loop(elevator::periodic, 1);
        io.followerRestarted = false;
        loop(elevator::periodic, 3); // its old count can still arrive
        io.follower = 0.0;
        loop(elevator::periodic, 20);
        assertEquals("neutral", told);
        assertTrue(elevator.isStoppedForSides());
        enable(false);
        loop(elevator::periodic, 20);
        enable(true);
        loop(elevator::periodic, 20);
        assertEquals("neutral", told, "the sides still count differently");
        assertTrue(elevator.isStoppedForSides());
        assertTrue(elevator.followerForgotItsHeight());
        elevator.resetEncoder();
        assertFalse(elevator.followerForgotItsHeight(), "both count from here");
    }

    /** Down there its new 0 is right, so a later stop has another reason, for example the belt. */
    @Test
    void aFollowerThatRestartsWhileLoweredForgetsNothing() {
        raiseTo(0.0);
        io.followerRestarted = true;
        loop(elevator::periodic, 1);
        assertTrue(elevator.followerForgotItsHeight(), "its count can still be the old one");
        io.followerRestarted = false;
        io.followerConnected = false;
        loop(elevator::periodic, 50);
        assertTrue(elevator.followerForgotItsHeight(), "a follower that does not answer proves nothing");
        io.followerConnected = true;
        loop(elevator::periodic, 50);
        assertFalse(elevator.followerForgotItsHeight(), "both sides agree");
        raiseTo(20.0);
        io.follower = 15.0;
        loop(elevator::periodic, 20);
        assertTrue(elevator.isStoppedForSides());
        assertFalse(elevator.followerForgotItsHeight());
    }

    /** A wheel that does what it is told at once. What it says can be spoiled. */
    private static final class FakeModule implements ModuleIO {
        boolean connected = true;
        boolean stale; // it answers again, but with an old sample
        boolean restarted;
        double lost;
        double position;
        private double velocity;
        private double saidPosition;
        private Rotation2d angle = new Rotation2d();
        private Rotation2d saidAngle = new Rotation2d();

        @Override
        public void updateInputs(ModuleIOInputs in) {
            position += velocity * loopSec;
            if (connected && !stale) {
                saidPosition = position - lost;
                saidAngle = angle;
            }
            in.driveConnected = in.turnConnected = in.turnEncoderConnected = connected;
            in.driveRestarted = restarted;
            in.drivePositionRad = saidPosition;
            in.driveVelocityRadPerSec = velocity;
            in.turnPosition = saidAngle;
            in.turnAbsolutePosition = saidAngle;
            in.odometryTimestamps = new double[] {Timer.getTimestamp()};
            in.odometryDrivePositionsRad = new double[] {saidPosition};
            in.odometryTurnPositions = new Rotation2d[] {saidAngle};
        }

        @Override public void setDriveVelocity(double radPerSec, double volts) { velocity = radPerSec; }
        @Override public void setDriveOpenLoop(double volts) { velocity = 0.0; }
        @Override public void setTurnPosition(Rotation2d rotation) { angle = rotation; }
    }

    private static void wheelsAnswer(boolean connected) {
        for (FakeModule wheel : wheels) {
            wheel.connected = connected;
        }
    }

    /** Drives like this, and the gyro turns with the robot. */
    private static void drive(double metersPerSec, double degPerSec, int loops) {
        for (int i = 0; i < loops; i++) {
            swerve.runVelocity(new ChassisSpeeds(metersPerSec, 0.0, Math.toRadians(degPerSec)));
            gyro.yawDeg += degPerSec * Constants.LOOP_PERIOD_SECS;
            loop(swerve::periodic, 1);
        }
    }

    private static double headingError(double expectedDeg) {
        return Math.abs(swerve.getPose().getRotation().minus(Rotation2d.fromDegrees(expectedDeg)).getDegrees());
    }

    private static String heading() {
        return "heading " + swerve.getPose().getRotation().getDegrees();
    }

    /** A loose CAN wire: the motor kept its power, and its distance is real. */
    @Test
    void theDistanceOfAGapIsNotLost() {
        drive(2.0, 0.0, 50);
        double before = swerve.getPose().getX();
        wheelsAnswer(false);
        drive(2.0, 0.0, 50);
        wheelsAnswer(true);
        drive(2.0, 0.0, 10);
        assertEquals(before + 2.4, swerve.getPose().getX(), 0.1);
    }

    /** The first answer after a gap can still be an old sample. The distance comes one loop later. */
    @Test
    void anOldSampleAfterAGapDoesNotLoseTheDistance() {
        drive(2.0, 0.0, 50);
        double before = swerve.getPose().getX();
        wheelsAnswer(false);
        drive(2.0, 0.0, 50);
        wheelsAnswer(true);
        for (FakeModule wheel : wheels) {
            wheel.stale = true;
        }
        drive(2.0, 0.0, 1);
        for (FakeModule wheel : wheels) {
            wheel.stale = false;
        }
        drive(2.0, 0.0, 9);
        assertEquals(before + 2.4, swerve.getPose().getX(), 0.1);
    }

    /** Somebody sets the pose after the wrong count came and before the report: the new pose stays. */
    @Test
    void aLateReportDoesNotMoveAPoseThatWasSetMeanwhile() {
        for (boolean shifted : new boolean[] {false, true}) {
            for (int late : new int[] {5, 20}) {
                repair();
                drive(2.0, 0.0, 50);
                wheelsAnswer(false);
                drive(0.0, 0.0, 100);
                wheelsAnswer(true);
                for (FakeModule wheel : wheels) {
                    wheel.lost = wheel.position;
                }
                drive(0.0, 0.0, 1);
                if (shifted) {
                    swerve.shiftPose(new Translation2d(5.0, 5.0).minus(swerve.getPose().getTranslation()), 1.0);
                } else {
                    swerve.resetPose(new Pose2d(5.0, 5.0, Rotation2d.kZero));
                }
                for (int i = 1; i < 30; i++) {
                    for (FakeModule wheel : wheels) {
                        wheel.restarted = i == late;
                    }
                    drive(0.0, 0.0, 1);
                }
                String how = "report " + late + " loops late, shifted " + shifted;
                assertEquals(5.0, swerve.getPose().getX(), 0.02, how);
                assertEquals(5.0, swerve.getPose().getY(), 0.02, how);
                assertTrue(headingError(0.0) < 1.0, how + ", " + heading());
            }
        }
    }

    private static Translation2d placeBefore; // where the robot was before the wheel in oneWheel lost its count

    /**
     * One drive motor restarts after 6 m, or only its wire is loose. Then the robot drives on, and the
     * report comes late. Both ways must end at the same pose.
     */
    private Pose2d oneWheel(boolean restarts, boolean gyroToo, int late, ChassisSpeeds then, Runnable meanwhile) {
        repair();
        swerve.resetPose(new Pose2d());
        double start = wheels[0].position;
        drive(2.0, 0.0, 150);
        drive(0.0, 0.0, 2);
        placeBefore = swerve.getPose().getTranslation();
        wheels[0].connected = false;
        gyro.connected = !gyroToo;
        drive(0.0, 0.0, 50);
        wheels[0].connected = gyro.connected = true;
        if (restarts) {
            wheels[0].lost += wheels[0].position - start; // more would be impossible, and dropped at once
        }
        for (int i = 0; i < 45; i++) {
            wheels[0].restarted = restarts && i == late;
            gyro.restarted = gyroToo && i == 0;
            gyro.yawDeg = gyroToo && i == 0 ? 0.0 : gyro.yawDeg;
            if (i == 3) {
                meanwhile.run();
            }
            swerve.runVelocity(then);
            gyro.yawDeg += Math.toDegrees(then.omegaRadiansPerSecond) * Constants.LOOP_PERIOD_SECS;
            loop(swerve::periodic, 1);
        }
        return swerve.getPose();
    }

    private static void assertSamePose(Pose2d expected, Pose2d is, double meters, double degrees, String how) {
        assertEquals(0.0, expected.getTranslation().getDistance(is.getTranslation()), meters, how);
        assertEquals(0.0, expected.getRotation().minus(is.getRotation()).getDegrees(), degrees, how);
    }

    /** The robot steers and turns meanwhile, so driving the step backward would not undo it. */
    @Test
    void aLateReportUndoesWhatTheStepDidWhileTheRobotDrivesOn() {
        for (ChassisSpeeds then : new ChassisSpeeds[] {new ChassisSpeeds(), new ChassisSpeeds(1.0, 0.0, 0.0),
                new ChassisSpeeds(1.0, 0.0, Math.toRadians(180)), new ChassisSpeeds(0.0, 1.0, 0.0)}) {
            for (boolean gyroToo : new boolean[] {false, true}) {
                for (int late : new int[] {0, 1, 6, 12, 24}) {
                    assertSamePose(oneWheel(false, gyroToo, late, then, () -> {}),
                        oneWheel(true, gyroToo, late, then, () -> {}), 0.05, 1.0,
                        "then " + then + ", the gyro restarts too: " + gyroToo + ", report " + late + " loops late");
                }
            }
        }
    }

    /** The driver sets the heading before the report comes. The position is still wrong, so it is repaired. */
    @Test
    void settingTheHeadingKeepsTheRepairOfThePosition() {
        for (int late : new int[] {5, 20}) {
            assertSamePose(oneWheel(false, false, late, new ChassisSpeeds(), swerve::zeroHeading),
                oneWheel(true, false, late, new ChassisSpeeds(), swerve::zeroHeading), 0.05, 1.0, "report " + late);
        }
    }

    /** A tag moves the pose by 1 cm before the report comes. That is no repair of a step of a meter. */
    @Test
    void aSmallCorrectionByTheTagsKeepsTheRepair() {
        Runnable shift = () -> swerve.shiftPose(new Translation2d(0.01, 0.0));
        Runnable frame = () -> swerve.addVisionMeasurement(
            new Pose2d(placeBefore.plus(new Translation2d(0.02, 0.0)), Rotation2d.kZero), Timer.getTimestamp(),
            VecBuilder.fill(0.5, 0.5, Swerve.IGNORED_HEADING));
        for (Runnable tags : new Runnable[] {shift, frame}) {
            for (boolean gyroToo : new boolean[] {false, true}) {
                assertSamePose(oneWheel(false, gyroToo, 20, new ChassisSpeeds(), tags),
                    oneWheel(true, gyroToo, 20, new ChassisSpeeds(), tags), 0.05, 1.0, "the gyro restarts too: " + gyroToo);
            }
        }
    }

    /** Frames that see the right place pull the pose there again. The report must not repair that part twice. */
    @Test
    void theReportRepairsOnlyWhatTheTagsLeft() {
        for (int late : new int[] {6, 20}) {
            for (double part : new double[] {0.3, 1.0}) {
                assertSamePose(oneWheel(false, false, late, new ChassisSpeeds(), () -> {}),
                    oneWheel(true, false, late, new ChassisSpeeds(), () -> swerve.shiftPose(
                        placeBefore.minus(swerve.getPose().getTranslation()).times(part), part)), 0.02, 1.0,
                    "shifted by " + part + ", report " + late);
            }
            assertSamePose(oneWheel(false, false, late, new ChassisSpeeds(), () -> {}),
                oneWheel(true, false, late, new ChassisSpeeds(), () -> {
                    for (int i = 0; i < 5; i++) {
                        swerve.addVisionMeasurement(new Pose2d(placeBefore, Rotation2d.kZero), Timer.getTimestamp(),
                            VecBuilder.fill(0.3, 0.3, Swerve.IGNORED_HEADING));
                    }
                }), 0.02, 1.0, "frames, report " + late);
        }
    }

    /** Slow loops at full speed are no gaps, so a restart must not take their way back. */
    @Test
    void whatTheWheelsRollInSlowLoopsIsNoDoubtfulStep() {
        for (boolean restarts : new boolean[] {false, true}) {
            repair();
            double full = Resolved.Swerve.maxLinearSpeedMps();
            loopSec = 0.06;
            drive(full, 0.0, 10);
            double before = swerve.getPose().getX();
            drive(full, 0.0, 20);
            wheels[0].restarted = restarts;
            drive(full, 0.0, 1);
            wheels[0].restarted = false;
            loopSec = Constants.LOOP_PERIOD_SECS;
            assertEquals(before + 21 * 0.06 * full, swerve.getPose().getX(), 0.05, "restart reported: " + restarts);
        }
    }

    /** The gyro and the drive motors lose power together, and the drive motors say so later than the gyro. */
    @Test
    void theHeadingStaysWhenTheDriveMotorsReportLate() {
        for (int late : new int[] {1, 10, 20, 24}) {
            repair();
            double[] before = new double[wheels.length];
            for (int i = 0; i < wheels.length; i++) {
                before[i] = wheels[i].position;
            }
            drive(0.0, 90.0, 50);
            swerve.resetPose(new Pose2d(3, 3, Rotation2d.fromDegrees(90)));
            gyro.connected = false;
            wheelsAnswer(false);
            drive(0.0, 0.0, 100);
            gyro.connected = true;
            gyro.restarted = true;
            gyro.yawDeg = 0.0;
            wheelsAnswer(true);
            for (int i = 0; i < wheels.length; i++) {
                wheels[i].lost += wheels[i].position - before[i]; // the way of the turn, so it looks like a turn back
            }
            for (int i = 0; i < 40; i++) {
                for (FakeModule wheel : wheels) {
                    wheel.restarted = i == late;
                }
                drive(0.0, 0.0, 1);
                gyro.restarted = false;
            }
            assertTrue(headingError(90.0) < 1.0, "report " + late + " loops late, " + heading());
            drive(0.0, 45.0, 50);
            assertTrue(headingError(135.0) < 1.0, "report " + late + " loops late, and the gyro is used again, " + heading());
        }
    }

    /** After a long gap every step is possible, so the report has to do it. */
    @Test
    void aReportedRestartAfterAGapDoesNotMoveThePose() {
        drive(2.0, 0.0, 50);
        wheelsAnswer(false);
        drive(0.0, 0.0, 100);
        wheels[0].restarted = true;
        wheelsAnswer(true);
        drive(0.0, 0.0, 1);
        wheels[0].restarted = false;
        double after = swerve.getPose().getX();
        wheels[0].lost = wheels[0].position; // the wrong count arrives a little later
        drive(0.0, 0.0, 20);
        assertEquals(after, swerve.getPose().getX(), 0.02);
    }

    /** The wrong count is there first, and the report comes up to a quarter of a second later. */
    @Test
    void aLateReportTakesTheStepOfTheGapBack() {
        for (int late : new int[] {0, 1, 5, 12}) {
            repair();
            drive(2.0, 0.0, 50);
            wheelsAnswer(false);
            drive(0.0, 0.0, 100);
            double before = swerve.getPose().getX();
            wheelsAnswer(true);
            for (FakeModule wheel : wheels) {
                wheel.lost = wheel.position;
                wheel.restarted = late == 0;
            }
            for (int i = 0; i < 20; i++) {
                drive(0.0, 0.0, 1);
                for (FakeModule wheel : wheels) {
                    wheel.restarted = i + 1 == late;
                }
            }
            assertEquals(before, swerve.getPose().getX(), 0.02, "report " + late + " loops late");
            drive(2.0, 0.0, 50);
            assertEquals(before + 2.0, swerve.getPose().getX(), 0.1, "and it counts on from there");
        }
    }

    /** The wheels missed the turn too, so they are no evidence against the gyro. */
    @Test
    void theWholeBusWasGoneWhileTheRobotTurned() {
        gyro.connected = false;
        wheelsAnswer(false);
        drive(0.0, 360.0, 25);
        gyro.connected = true;
        wheelsAnswer(true);
        drive(0.0, 0.0, 5);
        assertTrue(headingError(180.0) < 1.0, heading());
        assertTrue(swerve.gyroWarning().contains("old angle"));
    }

    @Test
    void theGyroAloneWasGoneWhileTheRobotTurned() {
        gyro.connected = false;
        drive(0.0, 360.0, 25);
        gyro.connected = true;
        drive(0.0, 0.0, 5);
        assertTrue(headingError(180.0) < 1.0, heading());
        assertTrue(swerve.gyroWarning().contains("old angle"));
    }

    /** Somebody says where the robot faces while the gyro is silent. Its old angle must not undo that. */
    @Test
    void aHeadingThatIsSetWhileTheGyroIsGoneStays() {
        for (double turnedDeg : new double[] {9.0, 45.0, 90.0, 180.0}) {
            for (String how : new String[] {"pose", "button", "tags"}) {
                for (boolean enabled : new boolean[] {true, false}) {
                    String what = how + " after " + turnedDeg + " degrees, enabled: " + enabled;
                    repair();
                    enable(enabled);
                    drive(0.0, 90.0, 20); // the gyro does not stand near 0
                    gyro.connected = false;
                    drive(0.0, 0.0, 5);
                    gyro.yawDeg += turnedDeg; // carried: the wheels do not see it
                    double facing = swerve.getPose().getRotation().getDegrees() + turnedDeg;
                    if (how.equals("pose")) {
                        swerve.resetPose(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(facing)));
                    } else if (how.equals("button")) {
                        swerve.zeroHeading();
                        facing = swerve.getPose().getRotation().getDegrees();
                    } else {
                        for (int i = 0; i < 400; i++) {
                            swerve.addVisionMeasurement(new Pose2d(swerve.getPose().getTranslation(),
                                Rotation2d.fromDegrees(facing)), Timer.getTimestamp(), VecBuilder.fill(0.1, 0.1, 0.1));
                            loop(swerve::periodic, 1);
                        }
                    }
                    assertTrue(headingError(facing) < 3.0, what + ", before the gyro is back: " + heading());
                    gyro.connected = true;
                    drive(0.0, 0.0, 5);
                    assertTrue(headingError(facing) < 3.0, what + ": " + heading());
                    drive(0.0, 90.0, 20);
                    assertTrue(headingError(facing + 36.0) < 4.0, what + ", and the gyro counts on: " + heading());

                    // The next gap is an ordinary one again: the gyro is right.
                    gyro.connected = false;
                    drive(0.0, 0.0, 5);
                    // Not to an angle near 0, which would look like a restart.
                    double more = Math.abs(Math.IEEEremainder(gyro.yawDeg + 60.0, 360.0)) < 40.0 ? 120.0 : 60.0;
                    gyro.yawDeg += more;
                    gyro.connected = true;
                    drive(0.0, 0.0, 5);
                    assertTrue(headingError(facing + 36.0 + more) < 4.0, what + ", the next gap: " + heading());
                }
            }
        }
    }

    /**
     * The robot was hit, the driver set the heading, and drove on for long. The gyro knows the whole turn, but
     * nobody knows that the hit came before the set, so its angle must not be used, however far the robot drove.
     */
    @Test
    void aHeadingThatIsSetAfterAHitStaysHoweverLongTheRobotDrivesOn() {
        gyro.yawDeg = 0.0;
        drive(0.0, 0.0, 5);
        swerve.zeroHeading();
        gyro.connected = false;
        drive(1.0, 0.0, 25);
        gyro.yawDeg += 90.0;
        swerve.zeroHeading();
        drive(1.0, 90.0, 1000);
        gyro.connected = true;
        drive(0.0, 0.0, 5);
        assertTrue(headingError(1800.0) < 1.0, heading());
        // The wheels alone drift, so the driver has to check, and has to know the button.
        assertTrue(swerve.gyroWarning().contains("check that forward is still forward"), swerve.gyroWarning());
        assertTrue(swerve.gyroWarning().contains("press the left bumper"), swerve.gyroWarning());
    }

    /** A swerve motor was silent in the gap too, but the tags agreed after it was back. */
    @Test
    void tagsAfterASilentMotorAreNews() {
        gyro.yawDeg = 0.0;
        drive(0.0, 0.0, 5);
        swerve.zeroHeading();
        gyro.connected = wheels[0].connected = false;
        drive(0.0, 0.0, 5);
        wheels[0].connected = true;
        gyro.yawDeg += 90.0; // carried
        for (int i = 0; i < 400; i++) {
            swerve.addVisionMeasurement(new Pose2d(swerve.getPose().getTranslation(), Rotation2d.fromDegrees(90.0)),
                Timer.getTimestamp(), VecBuilder.fill(0.1, 0.1, 0.1));
            loop(swerve::periodic, 1);
        }
        assertTrue(headingError(90.0) < 1.0, "before the gyro is back: " + heading());
        gyro.connected = true;
        drive(0.0, 0.0, 5);
        assertTrue(headingError(90.0) < 1.0, heading());
    }

    /** The gyro restarts in the gap and says so. In the gap after that it is right again. */
    @Test
    void aRestartEndsWhatWasSetWithoutTheGyro() {
        repair();
        gyro.connected = false;
        drive(0.0, 0.0, 5);
        swerve.resetPose(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(40.0)));
        gyro.connected = true;
        gyro.restarted = true;
        gyro.yawDeg = 0.0;
        drive(0.0, 0.0, 1);
        gyro.restarted = false;
        drive(0.0, 0.0, 20);
        assertTrue(headingError(40.0) < 1.0, heading());
        gyro.connected = false;
        drive(0.0, 0.0, 5);
        gyro.yawDeg += 60.0;
        gyro.connected = true;
        drive(0.0, 0.0, 5);
        assertTrue(headingError(100.0) < 1.0, "the next gap: " + heading());
    }

    /** A drive motor restarted in the same gap and says so late. That repairs the position, and not the heading. */
    @Test
    void aLateReportKeepsTheHeadingThatWasSetWithoutTheGyro() {
        Pose2d[] ends = new Pose2d[2];
        for (int run = 0; run < 2; run++) {
            repair();
            swerve.resetPose(new Pose2d());
            double start = wheels[0].position;
            drive(2.0, 0.0, 150);
            drive(0.0, 0.0, 2);
            wheels[0].connected = gyro.connected = false;
            drive(0.0, 0.0, 50);
            gyro.yawDeg += 90.0; // carried
            wheels[0].connected = true;
            wheels[0].lost += run == 1 ? wheels[0].position - start : 0.0;
            drive(0.0, 0.0, 2);
            swerve.zeroHeading();
            gyro.connected = true;
            drive(0.0, 0.0, 5);
            wheels[0].restarted = run == 1;
            drive(0.0, 0.0, 1);
            wheels[0].restarted = false;
            drive(1.0, 0.0, 20);
            ends[run] = swerve.getPose();
        }
        assertSamePose(ends[0], ends[1], 0.05, 1.0, "");
    }

    /** A gyro that never was silent is believed, whatever the tags said until now. */
    @Test
    void tagsDoNotOverruleAGyroThatAnswers() {
        repair();
        for (int i = 0; i < 20; i++) {
            swerve.addVisionMeasurement(swerve.getPose(), Timer.getTimestamp(), VecBuilder.fill(0.1, 0.1, 0.1));
            loop(swerve::periodic, 1);
        }
        double more = Math.abs(Math.IEEEremainder(gyro.yawDeg + 60.0, 360.0)) < 40.0 ? 120.0 : 60.0;
        gyro.yawDeg += more; // turned, and the wheels slipped
        drive(0.0, 0.0, 5);
        assertTrue(headingError(more) < 1.0, heading());
    }

    /** Tags that agreed before the gap say nothing about a turn during it. */
    @Test
    void tagsFromBeforeTheGapDoNotOverruleTheGyro() {
        for (boolean wheelsToo : new boolean[] {false, true}) {
            repair();
            Runnable frame = () -> swerve.addVisionMeasurement(swerve.getPose(), Timer.getTimestamp(),
                VecBuilder.fill(0.1, 0.1, 0.1));
            for (int i = 0; i < 20; i++) {
                frame.run();
                loop(swerve::periodic, 1);
            }
            gyro.connected = false;
            loop(swerve::periodic, 1);
            for (int i = 0; i < (wheelsToo ? 20 : 1); i++) {
                frame.run();
            }
            if (wheelsToo) {
                wheelsAnswer(false);
            }
            drive(0.0, 0.0, 5);
            gyro.yawDeg += 120.0; // carried
            gyro.connected = true;
            wheelsAnswer(true);
            drive(0.0, 0.0, 5);
            assertTrue(headingError(120.0) < 1.0, "the wheels were gone too: " + wheelsToo + ", " + heading());
        }
    }

    @Test
    void theGyroAloneRestartedAtNinetyDegrees() {
        for (boolean reported : new boolean[] {false, true}) {
            repair();
            drive(0.0, 90.0, 50);
            gyro.connected = false;
            drive(0.0, 0.0, 25);
            gyro.connected = true;
            gyro.restarted = reported;
            gyro.yawDeg = 0.0;
            drive(0.0, 0.0, 1);
            gyro.restarted = false;
            drive(0.0, 0.0, 5);
            assertTrue(headingError(90.0) < 1.0, "reported " + reported + ", " + heading());
            assertTrue(swerve.gyroWarning().contains("zero the heading"));
        }
    }

    /** Whatever comes first, the report or the wrong angle, "forward" stays, and the warning says what happened. */
    @Test
    void theGyroRestartsAndReportsItLate() {
        for (boolean enabled : new boolean[] {true, false}) {
            for (int gap : new int[] {0, 15}) {
                for (double rawYaw : new double[] {150.0, 15.0, -100.0}) {
                    for (int late : new int[] {-3, 0, 1, 5, 12}) {
                        repair();
                        drive(0.0, 90.0, 50);
                        gyro.yawDeg = Math.IEEEremainder(gyro.yawDeg, 360.0);
                        // The same heading with another raw yaw: 1 degree at a time, and the driver sets it again.
                        while (Math.abs(gyro.yawDeg - rawYaw) > 0.5) {
                            gyro.yawDeg += Math.signum(rawYaw - gyro.yawDeg) * Math.min(1.0, Math.abs(rawYaw - gyro.yawDeg));
                            loop(swerve::periodic, 1);
                        }
                        swerve.resetPose(new Pose2d(3, 3, Rotation2d.fromDegrees(90)));
                        drive(0.0, 0.0, 30);
                        enable(enabled);
                        gyro.connected = gap == 0;
                        drive(0.0, 0.0, gap);
                        gyro.connected = true;
                        for (int i = -3; i < 30; i++) {
                            gyro.restarted = i == late;
                            if (i == 0) {
                                gyro.yawDeg = 0.0;
                            }
                            drive(0.0, 0.0, 1);
                        }
                        String how = (enabled ? "enabled" : "disabled") + ", gap " + gap + ", raw yaw " + rawYaw
                            + ", report " + late + " loops after the angle: ";
                        assertTrue(headingError(90.0) < 1.0, how + heading());
                        assertTrue(swerve.gyroWarning().contains("restarted"), how + swerve.gyroWarning());
                        enable(true);
                        drive(0.0, 45.0, 50);
                        assertTrue(headingError(135.0) < 1.0, how + "and it is used again, " + heading());
                    }
                }
            }
        }
    }

    /** The robot was pushed by 15 degrees meanwhile, and the gyro's own angle happens to be near 0. */
    @Test
    void aDropoutNearZeroIsNoRestart() {
        gyro.connected = false;
        drive(0.0, 0.0, 10);
        gyro.connected = true;
        gyro.yawDeg = 5.0 + 360.0 * Math.round(gyro.yawDeg / 360.0);
        drive(0.0, 0.0, 2);
        swerve.zeroHeading();
        gyro.connected = false;
        drive(0.0, 0.0, 10);
        gyro.connected = true;
        gyro.yawDeg -= 15.0;
        drive(0.0, 0.0, 3);
        assertTrue(headingError(-15.0) < 1.0, heading());
        assertTrue(swerve.gyroWarning().contains("old angle"));
    }

    /** The whole bus was gone, so the wheels do not know that the robot turned to where the gyro says 0. */
    @Test
    void theWholeBusWasGoneAndTheGyroIsNearZero() {
        drive(0.0, 90.0, 50);
        gyro.yawDeg = 90.0 + 360.0 * Math.round(gyro.yawDeg / 360.0);
        drive(0.0, 0.0, 3);
        swerve.resetPose(new Pose2d(3, 3, Rotation2d.fromDegrees(90)));
        gyro.connected = false;
        wheelsAnswer(false);
        double[] before = new double[4];
        for (int i = 0; i < 4; i++) {
            before[i] = wheels[i].position;
        }
        drive(0.0, -90.0, 50);
        for (int i = 0; i < 4; i++) {
            wheels[i].lost += wheels[i].position - before[i]; // they slid, or somebody pushed the robot
        }
        gyro.connected = true;
        wheelsAnswer(true);
        drive(0.0, 0.0, 5);
        assertTrue(headingError(0.0) < 1.0, heading());
    }

    /** The robot is carried and turned while it is disabled, and ends where the gyro really says 0. */
    @Test
    void aRobotThatIsCarriedToTheGyrosZeroIsNoRestart() {
        gyro.yawDeg = 90.0 + 360.0 * Math.round(gyro.yawDeg / 360.0);
        drive(0.0, 0.0, 3);
        swerve.resetPose(new Pose2d(3, 3, Rotation2d.fromDegrees(90)));
        enable(false);
        drive(0.0, 0.0, 5);
        gyro.yawDeg -= 90.0;
        drive(0.0, 0.0, 3);
        assertTrue(headingError(0.0) < 1.0, heading());
    }

    @Test
    void aLoopWithoutASampleIsNoDropout() {
        gyro.empty = true;
        drive(0.0, 90.0, 1);
        gyro.empty = false;
        drive(0.0, 90.0, 9);
        assertTrue(headingError(18.0) < 1.0, heading());
        assertEquals("", swerve.gyroWarning());
    }

    /** The driver zeroes the heading before the gyro answers for the first time. */
    @Test
    void theFirstAnswerDoesNotTurnAHeadingThatIsSet() {
        FakeGyro late = new FakeGyro();
        late.connected = false;
        Swerve robot = new Swerve(late, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        loop(robot::periodic, 3);
        robot.zeroHeading();
        late.yawDeg = 90.0;
        late.connected = true;
        loop(robot::periodic, 5);
        assertEquals(0.0, headingDeg(robot), 0.1);
    }

    /** After the robot code started, the gyro's angle is no field heading until somebody says so. */
    @Test
    void theDriverIsToldThatForwardIsNotSet() {
        for (int how = 0; how < 3; how++) {
            FakeGyro first = new FakeGyro();
            Swerve robot = new Swerve(first, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
            enable(false);
            loop(robot::periodic, 3);
            assertFalse(robot.isForwardNotSet(), "nobody drives yet");
            enable(true);
            loop(robot::periodic, 3);
            assertTrue(robot.isForwardNotSet());
            robot.shiftPose(new Translation2d(1, 0));
            tags(robot, 20, Swerve.IGNORED_HEADING);
            assertTrue(robot.isForwardNotSet(), "a position says nothing about the heading");
            switch (how) {
                case 0: robot.zeroHeading(); break;
                case 1: robot.resetPose(new Pose2d()); break;
                default: tags(robot, 10, 0.1);
            }
            loop(robot::periodic, 1);
            assertFalse(robot.isForwardNotSet());
        }
    }

    private static void tags(Swerve robot, int frames, double headingStdDev) {
        for (int i = 0; i < frames; i++) {
            robot.addVisionMeasurement(new Pose2d(), Timer.getTimestamp(), VecBuilder.fill(0.1, 0.1, headingStdDev));
            loop(robot::periodic, 1);
        }
    }

    /** Frames that jump around the real heading: one of them agrees by accident long before the pose is there. */
    @Test
    void noisyTagsSetForwardOnlyWhenThePoseIsThere() {
        for (int seed = 0; seed < 20; seed++) {
            FakeGyro turned = new FakeGyro();
            turned.yawDeg = 18.0;
            Swerve robot = new Swerve(turned, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
            loop(robot::periodic, 3);
            Random noise = new Random(seed);
            enable(true);
            int frames = 0;
            for (; frames < 1000 && robot.isForwardNotSet() || frames == 0; frames++) {
                Rotation2d seen = Rotation2d.fromDegrees(8.0 * noise.nextGaussian());
                robot.addVisionMeasurement(new Pose2d(0, 0, seen), Timer.getTimestamp(), VecBuilder.fill(0.5, 0.5, 0.5));
                loop(robot::periodic, 1);
            }
            assertTrue(frames < 1000, "it has to be set some time");
            assertTrue(Math.abs(headingDeg(robot)) < 9.0, "seed " + seed + ", " + headingDeg(robot));
        }
    }

    /** One frame moves the heading only a little, so "forward" is set when the pose has arrived there. */
    @Test
    void oneFrameWithAnotherHeadingDoesNotSetForward() {
        FakeGyro turned = new FakeGyro();
        turned.yawDeg = 18.0;
        Swerve robot = new Swerve(turned, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        loop(robot::periodic, 3);
        for (int i = 0; i < 300; i++) {
            robot.addVisionMeasurement(new Pose2d(), Timer.getTimestamp(), VecBuilder.fill(0.5, 0.5, 0.5));
            loop(robot::periodic, 1);
            assertTrue(Math.abs(headingDeg(robot)) < 4.0 || robot.isForwardNotSet(), "frame " + i + ", " + headingDeg(robot));
        }
        assertFalse(robot.isForwardNotSet(), "the frames agree with each other: " + headingDeg(robot));
    }

    /** Moving the pose to the tags must not hide how far the tags moved it. */
    @Test
    void aCorrectionByTheTagsLeavesTheWheelOnlyPoseAlone() {
        swerve.resetPose(new Pose2d());
        drive(1.0, 0.0, 50);
        swerve.shiftPose(new Translation2d(0.0, 1.0));
        loop(swerve::periodic, 1);
        assertEquals(1.0, swerve.getVisionDivergenceMeters(), 0.02);
        assertEquals(0.0, swerve.getOdometryOnlyPose().getY(), 0.02);
        swerve.resetPose(new Pose2d(2, 2, Rotation2d.kZero));
        assertEquals(0.0, swerve.getVisionDivergenceMeters(), 1e-6, "a new placement counts for both");
    }

    /** People carry and turn the robot during one slow loop. The wheels stand still, and the gyro is right. */
    @Test
    void aRobotThatIsCarriedWhileDisabledKeepsItsGyro() {
        for (double carriedBy : new double[] {90.0, -45.0}) {
            repair();
            drive(0.0, 90.0, 25);
            enable(false);
            drive(0.0, 0.0, 5);
            gyro.yawDeg += carriedBy;
            drive(0.0, 0.0, 3);
            assertTrue(headingError(45.0 + carriedBy) < 1.0, "carried by " + carriedBy + ", " + heading());
        }
    }

    @Test
    void theElevator() {
        FakeElevator io = new FakeElevator();
        Elevator elevator = new Elevator(io);
        Runnable periodic = elevator::periodic;
        double high = ElevatorConstants.MAX_POSITION / 2.0;
        for (int i = 0; i <= 40; i++) { // raise it
            io.both(high * i / 40.0);
            elevator.setPosition(high);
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
        elevator.setPosition(high);
        loop(periodic, 50);
        assertEquals("neutral", told, "it must not drive " + high + " inches too high");

        elevator.resetEncoder(); // code that found the hard stop
        elevator.setPosition(high);
        loop(periodic, 5);
        assertFalse(elevator.isZeroLost());
        assertEquals("position", told);

        // One side stays behind: stop, but not for a single late reading.
        elevator.setPosition(high);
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

    @Test
    void everyMechanism() {
        for (FakeMechanisms.Part p : mechanisms.parts) {
            double far = 0.9 * (Math.abs(p.max) >= Math.abs(p.min) ? p.max : p.min); // from 0, wherever it is stowed
            for (int i = 0; i <= 20; i++) { // in small steps
                p.at = far * i / 20.0;
                p.goTo.accept(p.at);
                loop(p.periodic, 1);
            }
            assertEquals("position", p.told, p.name);
            p.at = 0.0;
            loop(p.periodic, 2);
            assertEquals("neutral", p.told, p.name + " restarted at 0");
            assertTrue(p.zeroLost.getAsBoolean(), p.name);
        }
    }

    /** A SPARK that restarts at 0 while its mechanism is there keeps working, so it must get the live values again. */
    @Test
    void theLiveValuesAreSentAgain() {
        for (FakeMechanisms.Part p : new FakeMechanisms().parts) {
            p.at = 0.0;
            loop(p.periodic, 2);
            p.settings.clear();
            loop(p.periodic, 1);
            assertEquals(List.of(), p.settings, p.name + " without a restart");
            p.restarted = true;
            loop(p.periodic, 1);
            p.restarted = false;
            assertFalse(p.zeroLost.getAsBoolean(), p.name);
            assertTrue(p.settings.containsAll(List.of("gains", "current limits", "soft limits")), p.name + p.settings);
        }

        FakeMechanisms.Part twoMotors = new FakeMechanisms().part("elevator");
        loop(twoMotors.periodic, 2);
        twoMotors.settings.clear();
        twoMotors.secondRestarted = true;
        loop(twoMotors.periodic, 1);
        assertTrue(twoMotors.settings.containsAll(List.of("gains", "current limits", "soft limits")),
            "the second motor of the elevator: " + twoMotors.settings);

        List<String> sent = new ArrayList<>();
        Shooter shooter = new Shooter(new ShooterIO() {
            @Override public void updateInputs(ShooterIOInputs in) { in.restarted = true; }
            @Override public void setGains(double kP, double kI, double kD, double kS, double kV) { sent.add("shooter gains"); }
            @Override public void setCurrentLimits(double supply, double stator) { sent.add("shooter limits"); }
        });
        Indexer indexer = new Indexer(new IndexerIO() {
            @Override public void updateInputs(IndexerIOInputs in) { in.restarted = true; }
            @Override public void setCurrentLimits(double supply, double stator) { sent.add("indexer limits"); }
        });
        EndEffector endEffector = new EndEffector(new EndEffectorIO() {
            @Override public void updateInputs(EndEffectorIOInputs in) { in.restarted = true; }
            @Override public void setCurrentLimits(double supply, double stator) { sent.add("end effector limits"); }
        });
        Intake intake = new Intake(new IntakeIO() {
            @Override public void updateInputs(IntakeIOInputs in) { in.rollerRestarted = true; }

            @Override
            public void setCurrentLimits(double pivotSupply, double pivotStator, double rollerSupply, double rollerStator) {
                sent.add("intake roller limits");
            }
        });
        for (Runnable periodic : new Runnable[] {
                shooter::periodic, indexer::periodic, endEffector::periodic, intake::periodic}) {
            loop(periodic, 1);
            loop(periodic, 1); // the first loop may send them anyway
        }
        for (String what : new String[] {
                "shooter gains", "shooter limits", "indexer limits", "end effector limits", "intake roller limits"}) {
            assertTrue(sent.lastIndexOf(what) > sent.indexOf(what), what + " in every loop with a restart: " + sent);
        }
    }

    /** What ZeroWatch says when a mechanism with 360 degrees of travel reads these angles, one after the other. */
    private static boolean lost(ZeroWatch zero, double loopSec, double... degrees) {
        for (double angle : degrees) {
            SimHooks.stepTiming(loopSec);
            zero.update(true, false, false, angle, 0.0, 360.0, Timer.getTimestamp());
        }
        return zero.isLost();
    }

    /** A turret swings through 107 degrees in 60 ms and 138 in 80 ms: that is a movement when the loop was that slow. */
    @Test
    void aSlowLoopInAFastSwingIsNoRestart() {
        assertFalse(lost(new ZeroWatch("test turret"), 0.02, 170, 136, 100));
        ZeroWatch zero = new ZeroWatch("test turret");
        lost(zero, 0.02, 170, 136);
        assertFalse(lost(zero, 0.06, 29), "60 ms");
        assertFalse(lost(zero, 0.08, -109), "80 ms");
        assertFalse(lost(zero, 0.15, -180), "150 ms");
        assertTrue(lost(zero, 0.02, -60), "120 degrees in a normal loop");
    }

    /** One wrong reading must not cost the mechanism for the rest of the match. */
    @Test
    void aReadingThatJumpsBackIsTrustedAgain() {
        ZeroWatch zero = new ZeroWatch("test turret");
        assertTrue(lost(zero, 0.02, 150, 0), "nobody knows yet what this is");
        assertTrue(lost(zero, 0.02, 0, 0));
        assertFalse(lost(zero, 0.02, 148), "only the reading was wrong");

        // It restarted, and somebody pushes it: it passes 150 without a jump, and is somewhere else.
        assertTrue(lost(zero, 0.02, 150, 0));
        for (double angle = 0.0; angle <= 170.0; angle += 10.0) {
            assertTrue(lost(zero, 0.02, angle));
        }

        // A restart that was reported stays one.
        zero = new ZeroWatch("test turret");
        lost(zero, 0.02, 150, 0);
        SimHooks.stepTiming(0.02);
        zero.update(true, true, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
        assertTrue(lost(zero, 0.02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 150), "also after a while");
    }

    /** 80 to 120 ms allow a long way, but not from a standstill to exactly 0. */
    @Test
    void aRestartInASlowLoopIsFound() {
        for (double loopSec : new double[] {0.04, 0.08, 0.1, 0.12}) {
            assertTrue(lost(new ZeroWatch("test turret"), loopSec, 150, 150, 0), loopSec + " s");
            assertTrue(lost(new ZeroWatch("test turret"), loopSec, 148, 150, 152, 0), loopSec + " s, and it moved a little");
        }
        assertFalse(lost(new ZeroWatch("test turret"), 0.08, 170, 85, 0), "it was on its way to 0");
    }

    /** What moves during a gap or a slow loop can pass the old position, so that is no proof. */
    @Test
    void afterAGapOrASlowLoopNothingIsTrustedAgain() {
        ZeroWatch zero = new ZeroWatch("test turret");
        lost(zero, 0.02, 150, 0);
        assertTrue(lost(zero, 0.06, 148), "a slow loop");
        zero = new ZeroWatch("test turret");
        lost(zero, 0.02, 150, 0);
        SimHooks.stepTiming(0.02);
        zero.update(false, false, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
        assertTrue(lost(zero, 0.02, 148), "a gap");
    }

    /** It moves on after the restart, so it is not at exactly 0 any more, and the report comes late. */
    @Test
    void aMechanismThatRestartsWhileItMovesIsFound() {
        for (double perLoop : new double[] {1.0, 4.0, 8.0, 12.0, -8.0, -12.0}) {
            for (int late = 0; late <= 5; late++) {
                for (boolean restarts : perLoop > 0.0 ? new boolean[] {true, false} : new boolean[] {true}) {
                    ZeroWatch zero = new ZeroWatch("test turret");
                    double at = 60.0 - 5 * perLoop;
                    for (int i = 0; i < 5; i++) {
                        lost(zero, 0.02, at += perLoop);
                    }
                    at = restarts ? 0.0 : at;
                    for (int i = 0; i < 10; i++) {
                        at += perLoop;
                        SimHooks.stepTiming(0.02);
                        zero.update(true, i == late, false, at, 0.0, 360.0, Timer.getTimestamp());
                    }
                    assertEquals(restarts, zero.isLost(), perLoop + " degrees per loop, report " + late
                        + " loops late, it " + (restarts ? "lost" : "kept") + " its position");
                }
            }
        }
    }

    /** Something slow comes before a mechanism in one loop. The robot's clock stands still in a loop, the mechanism does not. */
    @Test
    void aStallBeforeTheReadingIsNoRestart() {
        double[] loopStart = {Timer.getFPGATimestamp()};
        RobotController.setTimeSource(() -> (long) (loopStart[0] * 1e6));
        try {
            for (FakeMechanisms.Part p : new FakeMechanisms().parts) {
                double perSec = 3.2 * p.travel();
                for (int i = 0; i < 12; i++) {
                    double stall = i == 6 ? 0.1 : 0.0;
                    SimHooks.stepTiming(stall > 0.0 ? 0.02 : i == 7 ? 0.0 : 0.02);
                    loopStart[0] = Timer.getFPGATimestamp();
                    SimHooks.stepTiming(stall);
                    p.at = i < 2 ? p.min : Math.min(p.max, p.at + perSec * (stall + 0.02));
                    p.periodic.run();
                    assertFalse(p.zeroLost.getAsBoolean(), p.name + ", loop " + i + ", at " + p.at);
                }
            }
        } finally {
            RobotController.setTimeSource(RobotController::getFPGATime);
        }
    }

    /** A turret starts to swing across 0 in a slow loop. Its speed before says nothing, its motor's speed now does. */
    @Test
    void aSwingThatStartsInASlowLoopIsNoRestart() {
        for (boolean healthy : new boolean[] {true, false}) {
            FakeMechanisms fakes = new FakeMechanisms();
            FakeMechanisms.Part p = fakes.part("turret");
            for (int i = 0; i <= 20; i++) {
                p.at = p.away(0.29) * i / 20.0;
                loop(p.periodic, 1);
            }
            loop(p.periodic, 5);
            p.speed = healthy ? -Math.signum(p.at) * 2.0 * 0.29 * p.travel() / 0.08 : 0.0;
            p.at = 0.0;
            loopSec = 0.08;
            loop(p.periodic, 1);
            loopSec = Constants.LOOP_PERIOD_SECS;
            assertEquals(!healthy, p.zeroLost.getAsBoolean(), "its motor turns: " + healthy);
        }
    }

    /** What keeps a healthy mechanism on, and what finds a late report. */
    @Test
    void theLimitsOfTheZeroCheck() {
        assertFalse(lost(new ZeroWatch("test turret"), 0.3, 150, 150, 0), "in 300 ms it can go anywhere");
        ZeroWatch zero = new ZeroWatch("test turret");
        lost(zero, 0.02, 150, 130, 130); // the same reading twice: no new one came in that loop
        assertFalse(lost(zero, 0.08, 0), "it was on its way two loops ago");

        zero = new ZeroWatch("test turret");
        lost(zero, 0.02, 60, 60, 0);
        for (int i = 0; i < 19; i++) {
            assertFalse(lost(zero, 0.02, 0), "too little to be impossible");
        }
        SimHooks.stepTiming(0.02);
        zero.update(true, true, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
        assertTrue(zero.isLost(), "the report comes 0.4 s later");
    }

    /** While it had no power it sank, so it does not count from where it was, and it does not read 0 either. */
    @Test
    void aSmallStepOverAGapWithAReportIsALostZero() {
        for (int late : new int[] {0, 1, 10}) {
            ZeroWatch zero = new ZeroWatch("test turret");
            lost(zero, 0.02, 30, 30, 30);
            for (int i = 0; i < 10; i++) {
                SimHooks.stepTiming(0.02);
                zero.update(false, false, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
            }
            for (int i = 0; i < 20; i++) {
                SimHooks.stepTiming(0.02);
                zero.update(true, i == late, false, 18.0, 0.0, 360.0, Timer.getTimestamp());
            }
            assertTrue(zero.isLost(), "report " + late + " loops late");
        }
    }

    /** Its controller has no power, somebody lifts it to reach the wire, and then it reads 0 again. */
    @Test
    void aLongGapWithARestartIsALostZeroWhateverItReads() {
        for (double gapSec : new double[] {0.1, 0.5, 0.9, 1.1, 5.0, 60.0}) {
            for (int report : new int[] {-2, -1, 0, 1, 20, 200, 350}) { // never, in the gap, with the first answer, and later
                String what = gapSec + " s without an answer, report " + report;
                ZeroWatch zero = new ZeroWatch("test elevator");
                assertFalse(lost(zero, 0.02, 0, 1, 0, 0), what);
                int gap = (int) Math.round(gapSec / 0.02);
                for (int i = 1; i < gap; i++) {
                    SimHooks.stepTiming(0.02);
                    zero.update(false, report == -1 && i == gap / 2, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
                }
                for (int i = 0; i < 400; i++) {
                    SimHooks.stepTiming(0.02);
                    zero.update(true, i == report, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
                }
                // 7 s later it has nothing to do with the gap.
                assertEquals(gapSec > 1.0 && report != -2 && report != 350, zero.isLost(), what);
                zero.zeroed();
                assertFalse(lost(zero, 0.02, 0, 0, 0), what + ", and then the code found the hard stop");
            }
        }
    }

    /** The robot code was slow, and the controller answered before and after. That is no gap in its answers. */
    @Test
    void aSlowLoopNearZeroIsNoGap() {
        ZeroWatch zero = new ZeroWatch("test elevator");
        assertFalse(lost(zero, 0.02, 0, 1, 0, 0));
        SimHooks.stepTiming(1.5);
        zero.update(true, true, false, 0.0, 0.0, 360.0, Timer.getTimestamp());
        assertFalse(zero.isLost());
    }

    /** The battery sags, and every controller restarts while its mechanism is down. That happens in a match. */
    @Test
    void shortDropoutsNearZeroSwitchNothingOff() {
        loop(elevator::periodic, 5); // repair() has run only the swerve for a while
        for (int i = 0; i < 10; i++) {
            io.connected = false;
            loop(elevator::periodic, 25);
            io.connected = true;
            io.restarted = true;
            loop(elevator::periodic, 1);
            io.restarted = false;
            loop(elevator::periodic, 10);
            assertFalse(elevator.isZeroLost(), "dropout " + i);
        }
        io.connected = false;
        loop(elevator::periodic, 250);
        io.connected = true;
        io.restarted = true;
        loop(elevator::periodic, 1);
        io.restarted = false;
        elevator.setPosition(20.0);
        loop(elevator::periodic, 5);
        assertTrue(elevator.isZeroLost(), "5 s without power");
        assertEquals("neutral", told);
    }

    /** The code found the hard stop: the new position arrives a loop or two later, and that jump is no lost zero. */
    @Test
    void aZeroThatTheCodeSetsMayArriveLate() {
        ZeroWatch zero = new ZeroWatch("test turret");
        SimHooks.stepTiming(0.02);
        zero.update(true, false, true, 170.0, 0.0, 360.0, Timer.getTimestamp());
        assertTrue(zero.isLost());
        zero.zeroed();
        assertFalse(lost(zero, 0.02, 170, 170, 0, 0, 0, 0, 0));
        assertTrue(lost(zero, 0.02, 100), "and then it is watched again");
    }

    /** A gyro whose yaw the test sets. The wheels stand still. */
    private static final class FakeGyro implements GyroIO {
        boolean connected = true;
        boolean restarted;
        boolean empty; // it answers, but no sample came in this loop
        double yawDeg;

        @Override
        public void updateInputs(GyroIOInputs in) {
            in.connected = connected;
            in.restarted = restarted;
            in.yawPosition = Rotation2d.fromDegrees(yawDeg);
            in.odometryYawPositions = empty ? new Rotation2d[0] : new Rotation2d[] {in.yawPosition};
            in.odometryYawTimestamps = new double[in.odometryYawPositions.length];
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
        // Without a gyro, the 0.04 m that this wheel did not count turn the heading a little: more on a small robot.
        Translation2d wheel = SwerveConstants.MODULE_TRANSLATIONS[0];
        double turn = Math.toDegrees(0.04 * Math.abs(wheel.getY()) / (4.0 * wheel.getSquaredNorm()));
        assertEquals(0.0, headingDeg(swerve), 1.1 * turn);
        swerve.resetPose(new Pose2d(1, 1, Rotation2d.kZero));
        loop(drive, 1);
        assertEquals(1.04, swerve.getPose().getX(), 0.05);
    }
}
