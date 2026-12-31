package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.function.Supplier;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import org.littletonrobotics.junction.networktables.LoggedNetworkString;

import frc.robot.auto.AutoComposer;
import frc.robot.subsystems.vision.VisionIO;

/**
 * Drives the whole simulated robot the way {@link Robot} does, one 20 ms loop at
 * a time, for tests of what the robot DOES: press a button, enable, and look at
 * where it went.
 *
 * <p>The mode methods below copy Robot.java line for line, because a test cannot
 * build Robot itself (it opens network ports). {@code RobotModeCallsTest} checks
 * that Robot still makes the same calls.
 *
 * <p>One robot per test class: some motor controllers cannot be created twice.
 */
final class RobotHarness {

    /** A camera the test controls. {@code seen} null means no tag in view. */
    static final class FakeCamera implements VisionIO {
        static final double NEAR = 0.4 * Constants.VisionConstants.MAX_TAG_DISTANCE_METERS; // inside every team's limit
        Supplier<Pose2d> seen = () -> null;
        int tags = 1;
        double tagDistance = NEAR;
        boolean connected = true;
        boolean ambiguous = false;
        double height = 0.0;
        double timestamp = Double.NaN; // NaN: a new frame in every loop

        @Override
        public void updateInputs(VisionIOInputs in) {
            Pose2d pose = seen.get();
            in.cameraConnected = new boolean[] {connected};
            in.cameraSeesTarget = new boolean[] {pose != null};
            in.hasObservation = new boolean[] {pose != null};
            Pose2d p = pose == null ? new Pose2d() : pose;
            in.observationXMeters = new double[] {p.getX()};
            in.observationYMeters = new double[] {p.getY()};
            in.observationThetaRad = new double[] {p.getRotation().getRadians()};
            in.observationTimestamp = new double[] {Double.isNaN(timestamp) ? Timer.getTimestamp() : timestamp};
            in.observationTagCount = new int[] {tags};
            in.observationAvgTagDist = new double[] {tagDistance};
            in.observationAmbiguous = new boolean[] {ambiguous};
            in.observationHeightMeters = new double[] {height};
        }
    }

    enum Mode { DISABLED, AUTO, TELEOP, TEST }

    final FakeCamera camera = new FakeCamera();
    final RobotContainer robot;
    final XboxControllerSim driver;
    final XboxControllerSim operator;

    private Mode mode = Mode.DISABLED;
    private Command auto;
    /** Runs in autonomous in place of the selected auto. A command runs only once: set it for each test. */
    Command customAuto;

    RobotHarness() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        DriverStationSim.resetData();
        driver = new XboxControllerSim(0); // only after HAL.initialize
        operator = new XboxControllerSim(1);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        robot = new RobotContainer(camera);
        robot.setDisabled();
        run(0.1);
    }

    /** Disabled, no buttons, no camera, no auto, standing at {@code pose}. For the start of each test. */
    void reset(Pose2d pose) {
        camera.seen = () -> null;
        camera.tags = 1;
        camera.ambiguous = false;
        camera.height = 0.0;
        camera.timestamp = Double.NaN;
        customAuto = null;
        releaseAll();
        alliance(AllianceStationID.Blue1);
        select("None");
        setMode(Mode.DISABLED);
        run(5.0); // longer than any "recent" time in Vision, and long enough to stand still
        robot.swerve.resetPose(pose);
    }

    void alliance(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
    }

    void releaseAll() {
        for (XboxControllerSim c : new XboxControllerSim[] {driver, operator}) {
            for (int button = 1; button <= 10; button++) {
                c.setRawButton(button, false);
            }
            for (int axis = 0; axis < 6; axis++) {
                c.setRawAxis(axis, 0.0);
            }
            c.setPOV(-1);
            c.notifyNewData();
        }
    }

    /** Selects an auto, as the dashboard would. */
    void select(String name) {
        SmartDashboard.updateValues();
        NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Auto Mode/selected").setString(name);
        SmartDashboard.updateValues();
        robot.autoChooser.periodic(); // AdvantageKit's logger calls this on a robot
        assertEquals(name, robot.autoChooser.get(), "the auto must be in the chooser");
    }

    /** Composes a routine, as somebody at a dashboard would. */
    void compose(String steps) {
        type(steps);
        assertTrue(robot.autoComposer.isValid(), robot.autoComposer.report());
    }

    /** Types a routine that may be wrong. */
    void type(String steps) {
        NetworkTableInstance.getDefault().getEntry(AutoComposer.STEPS_KEY).setString(steps);
        try { // AdvantageKit's logger reads the topic on a robot
            var input = AutoComposer.class.getDeclaredField("stepsInput");
            input.setAccessible(true);
            ((LoggedNetworkString) input.get(robot.autoComposer)).periodic();
        } catch (ReflectiveOperationException ex) {
            throw new IllegalStateException(ex);
        }
        run(0.1);
    }

    void setMode(Mode next) {
        if (next == mode) {
            return;
        }
        switch (mode) { // Robot.xxxExit
            case AUTO: robot.forgetButtonPresses(); break;
            case TEST: robot.stopSysId(); break;
            default: break;
        }
        DriverStationSim.setEnabled(next != Mode.DISABLED);
        DriverStationSim.setAutonomous(next == Mode.AUTO);
        DriverStationSim.setTest(next == Mode.TEST);
        DriverStationSim.notifyNewData();
        mode = next;
        switch (next) { // Robot.xxxInit
            case DISABLED: robot.setDisabled(); break;
            case AUTO:
                auto = customAuto != null ? robot.guardAuto(customAuto) : robot.getAutonomousCommand();
                CommandScheduler.getInstance().schedule(auto);
                break;
            case TELEOP:
                if (auto != null) {
                    auto.cancel();
                }
                robot.forgetButtonPresses();
                break;
            case TEST:
                CommandScheduler.getInstance().cancelAll();
                robot.setTestMode();
                robot.forgetButtonPresses();
                break;
        }
    }

    /** Runs the robot for this long. */
    void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / Constants.LOOP_PERIOD_SECS); i++) {
            SimHooks.stepTiming(Constants.LOOP_PERIOD_SECS);
            DriverStationSim.notifyNewData();
            if (mode == Mode.TELEOP) {
                robot.driveTeleop();
            } else if (mode == Mode.TEST) {
                robot.runTestMode();
            }
            CommandScheduler.getInstance().run();
            robot.periodic();
        }
    }

    Pose2d pose() { return robot.swerve.getPose(); }

    double speed() {
        var s = robot.swerve.getRobotRelativeSpeeds();
        return Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond);
    }

    static Pose2d at(double x, double y, double degrees) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
    }

    void close() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }
}
