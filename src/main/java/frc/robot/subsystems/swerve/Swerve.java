// Based on AdvantageKit's template projects: Copyright (c) 2021-2026 Littleton Robotics.
// http://github.com/Mechanical-Advantage
// BSD license, in the NOTICE file at the root of this project. Changed for this template.

package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.time.Instant;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.DriveFeedforwards;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.BuildConstants;
import frc.robot.Constants;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.RobotState;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.hardware.SwerveCalibration;
import frc.robot.hardware.SwerveCalibration.Corner;
import frc.robot.hardware.SwerveCalibration.Routine;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;

/**
 * AdvantageKit-native swerve drivetrain (replaces the CTRE SwerveDrivetrain
 * wrapper). Owns a {@link GyroIO} + four {@link Module}s, runs WPILib kinematics
 * + a {@link SwerveDrivePoseEstimator}, and (because every device is behind an
 * IO layer) the WHOLE drivetrain now replays deterministically.
 *
 * Functionality retained from the previous CTRE version: field-centric teleop
 * driving (alliance handled by the caller), X-lock brake, PathPlanner AutoBuilder
 * path following, vision pose fusion via {@link #addVisionMeasurement}, drive
 * SysId, alliance/operator heading zeroing, and full state logging.
 *
 * {@code implements Subsystem} only so SysId + PathPlanner (the command-based
 * external tools) can require it; it is driven directly (no default command), and
 * {@link #periodic()} is called manually from RobotContainer.
 *
 * <p><b>Nobody driving means stopped.</b> A motor controller keeps the last speed
 * it was given, and an interrupted path sends no final "stop". So whatever moves
 * the robot (the sticks, a path, AutoAlign, SysId) has to command it again every
 * loop, and {@link #periodic()} stops the robot when the commands end.
 *
 * Odometry samples arrive from {@link PhoenixOdometryThread} at
 * {@link SwerveConstants#ODOMETRY_FREQUENCY_HZ} for Kraken modules + the Pigeon
 * (polled on the rio bus, timesync-blocked on a CANivore CAN FD bus); NEO/sim
 * modules fall back to one sample per 50 Hz loop. Every sample is fed into the
 * pose estimator.
 *
 * <p><b>Swerve calibration.</b> On a real robot a module with no encoder offset
 * or no inversion (typed in SwerveConstants or measured) refuses the whole
 * drivetrain: all four modules get neutral output, never three wheels driving
 * beside a fourth at neutral, and the Dashboard raises a HIGH alert naming the
 * module. The
 * measuring routine ({@link SwerveCalibration.Routine}) runs here, every loop,
 * and only does anything on a disabled real robot in Test mode with no FMS.
 * A person drives it with two NetworkTables buttons, {@value #CALIBRATION_NEXT}
 * and {@value #CALIBRATION_CANCEL}, and reads the prompt at
 * SwerveCalibration/Prompt (an AdvantageKit output) and in the Driver Station
 * console.
 */
public class Swerve implements Subsystem {

    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    private final Module[] modules = new Module[4]; // FL, FR, BL, BR

    private final SwerveDriveKinematics kinematics = SwerveConstants.KINEMATICS;
    private static final double ODOMETRY_STD_DEV = 0.1; // WPILib's own number, in meters and radians
    private final SwerveDrivePoseEstimator poseEstimator;
    // Wheel-odometry-only twin of the estimator (never sees vision). Logged so
    // "is vision helping or hurting?" is answerable from any log.
    private final SwerveDriveOdometry odometryOnly;

    private Rotation2d rawGyroRotation = new Rotation2d(); // the gyro's yaw plus gyroOffset, or from the wheels
    private Rotation2d headingInPose = new Rotation2d(); // the last rawGyroRotation that the pose estimator got
    private Rotation2d gyroOffset = new Rotation2d();
    private boolean usingGyro = false;
    private boolean gyroSeen = false;
    private boolean headingSet = false; // somebody or a camera has said where the robot faces
    private boolean headingSetWithoutGyro = false; // while the gyro was silent, so its old offset is out of date
    // After a reported restart the wheels give the heading for a moment, because the gyro's
    // wrong angle can arrive a little before the report or a little after it.
    private static final int LOOPS_WITHOUT_GYRO = 10;
    private int loopsWithoutGyro = 0;
    private Rotation2d wheelRotation = new Rotation2d(); // how far the wheels alone say the robot has turned
    // Heading minus wheelRotation in the last 0.5 s, the oldest first: the way back to the
    // heading from before the restart.
    private static final int LOOPS_TO_REMEMBER = 25;
    private final Deque<Rotation2d> headingOverWheels = new ArrayDeque<>();
    private final OdometryReplay odometryReplay = new OdometryReplay(kinematics, LOOPS_TO_REMEMBER);
    private double[] doubtfulMeters = new double[4]; // of samples that are not in the pose yet
    private int poseRepairs = 0;
    private boolean wheelsKnow = true; // all wheels have answered since the gyro was used last
    private final Alert gyroCameBackAlert = new Alert("", AlertType.kWarning);
    private final Alert forwardNotSetAlert = new Alert(
        "Forward is not set. Point the robot away from the driver and press the left bumper.", AlertType.kWarning);
    private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(), new SwerveModulePosition(),
        new SwerveModulePosition(), new SwerveModulePosition()
    };

    private final SysIdRoutine sysId;

    /** The NetworkTables button that starts the calibration routine and moves it on. */
    public static final String CALIBRATION_NEXT = "/SwerveCalibration/Next";
    /** The NetworkTables button that stops the routine without storing anything. */
    public static final String CALIBRATION_CANCEL = "/SwerveCalibration/Cancel";

    private SwerveCalibration.Status calibration;
    private final Routine calibrationRoutine = new Routine();
    private final LoggedNetworkBoolean calibrationNext = new LoggedNetworkBoolean(CALIBRATION_NEXT, false);
    private final LoggedNetworkBoolean calibrationCancel = new LoggedNetworkBoolean(CALIBRATION_CANCEL, false);
    private String calibrationWriteProblem = "";
    // The routine stopped while the robot was enabled: the values are written
    // into the devices on the next disabled loop (ModuleIO.setCalibration is
    // never called while enabled), and every module stays refused until then.
    private boolean calibrationApplyPending = false;
    // The values were just written: the modules stay refused until one
    // periodic() has read the devices with them, so no command runs on inputs
    // that still hold the routine's offset-0, uninverted readings.
    private boolean calibrationReleasePending = false;
    // True while the calibration (missing, or being measured) forbids driving.
    private boolean calibrationRefuses = false;

    /** Logged as an input, so replaying a log also replays that the robot refused to drive. */
    @AutoLog
    static class RefusalInputs {
        public boolean refused = false;
    }
    private final RefusalInputsAutoLogged refusal = new RefusalInputsAutoLogged();

    // ------------------------------------------------------------------
    // LIVE TUNABLES. One set for the whole drivetrain, pushed to all four
    // modules: four modules that disagree about a gain is a robot that drives
    // crabbed, so there is deliberately no per-module control here.
    //
    // The gains are in the template's ONE source of truth - volts and WHEEL
    // radians - and each ModuleIO converts them to its controller's units at the
    // same seam it uses at boot. That matters more here than anywhere else on the
    // robot: Tuner X reports ROTOR-referenced numbers, and pasting one of those
    // into a wheel-referenced field is the classic swerve mistake.
    //
    // NOT here, and not by oversight: the gear ratios, the wheel radius, the
    // track width, the CAN IDs, the motor inversions and the CANcoder offsets.
    // Those describe what the robot IS. See the comments beside them in
    // SwerveConstants.
    // ------------------------------------------------------------------
    private static final String GROUP = "Driving";

    private final LoggedTunableNumber driveKs = new LoggedTunableNumber(
        TunableSpec.number("Swerve/DriveKs", SwerveConstants.DRIVE_kS)
            .label("Drive: voltage to just start rolling")
            .group(GROUP)
            .unit("volts")
            .range(0.0, 2.0)
            .step(0.01)
            .constant("SwerveConstants.DRIVE_kS")
            .describe("The push it takes to beat friction and get the wheels turning at all. "
                    + "Raise it if the robot ignores very small stick inputs.")
            .build());
    private final LoggedTunableNumber driveKv = new LoggedTunableNumber(
        TunableSpec.number("Swerve/DriveKv", Resolved.Swerve.driveKv())
            .label("Drive: voltage per unit of wheel speed")
            .group(GROUP)
            .unit("volts per wheel radian/sec")
            .range(LiveRanges.min("Swerve/DriveKv"), LiveRanges.max("Swerve/DriveKv"))
            .step(0.001)
            .constant("SwerveConstants.DRIVE_kV")
            .describe("How much voltage it takes to hold a given driving speed. This is the "
                    + "number that makes the robot go as fast as it was asked to; the P gain "
                    + "below only trims what is left. Above about 0.5 the robot would top out "
                    + "at walking pace, so nothing up there is a real value.")
            .build());
    private final LoggedTunableNumber driveKa = new LoggedTunableNumber(
        TunableSpec.number("Swerve/DriveKa", SwerveConstants.DRIVE_kA)
            .label("Drive: extra voltage while speeding up")
            .group(GROUP)
            .unit("volts per wheel radian/sec squared")
            .range(0.0, 0.2)
            .step(0.001)
            .constant("SwerveConstants.DRIVE_kA")
            .describe("Extra push while the robot is changing speed, which helps a path that "
                    + "asks for hard acceleration. Leave it at zero until SysId gives you a "
                    + "number. NEO drivetrains ignore it: their controller has no such term.")
            .build());
    private final LoggedTunableNumber driveKp = new LoggedTunableNumber(
        TunableSpec.number("Swerve/DriveKp", SwerveConstants.DRIVE_kP)
            .label("Drive: how hard it corrects a speed error")
            .group(GROUP)
            .unit("volts per wheel radian/sec of error")
            .range(0.0, 1.0)
            .step(0.002)
            .constant("SwerveConstants.DRIVE_kP")
            .describe("How hard a wheel pushes when it is not going the speed it was asked "
                    + "for. Raise it if the robot feels sluggish to obey; lower it if the "
                    + "drivetrain buzzes or fights itself when standing still.")
            .build());
    private final LoggedTunableNumber turnKp = new LoggedTunableNumber(
        TunableSpec.number("Swerve/SteerKp", SwerveConstants.TURN_kP)
            .label("Steering: how hard it holds its angle")
            .group(GROUP)
            .unit("volts per wheel radian of error")
            .range(0.0, 100.0)
            .step(0.5)
            .constant("SwerveConstants.TURN_kP")
            .describe("How hard each wheel twists to point where it was told. Too low and the "
                    + "robot drives crabbed on a hard turn; too high and the wheels shudder "
                    + "and the whole robot shakes while standing still. Lower this one FIRST "
                    + "when the wheels fight each other.")
            .build());
    private final LoggedTunableNumber turnKd = new LoggedTunableNumber(
        TunableSpec.number("Swerve/SteerKd", SwerveConstants.TURN_kD)
            .label("Steering: damping")
            .group(GROUP)
            .unit("volts per wheel radian/sec of error change")
            .range(0.0, 5.0)
            .step(0.01)
            .constant("SwerveConstants.TURN_kD")
            .describe("Slows each wheel as it arrives at its angle. Raise it a little if the "
                    + "wheels overshoot and rock. On a NEO drivetrain the timing of this term "
                    + "differs from a Kraken, so re-check it after switching motors.")
            .build());

    // ---- Frozen while the robot is enabled ----
    // A current limit is what stands between a module stalled against a wall and
    // a cooked motor. Changing it mid-push - in either direction - changes how
    // hard the drivetrain is allowed to shove, under a driver who did not ask for
    // that. The edit is held and applied at the next disable.
    private final LoggedTunableNumber driveCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Swerve/DriveCurrentLimit", Resolved.Swerve.driveCurrentLimit())
            .label("Drive: motor current limit")
            .group(GROUP)
            .unit("amps")
            // The ceiling is a statement about the motor that is actually fitted:
            // a NEO held anywhere near the Kraken's 90 A figure overheats, so the
            // control cannot be dragged there on a NEO robot (120 A on a Kraken,
            // 80 A on a NEO; see frc.robot.hardware.Motor).
            .range(LiveRanges.min("Swerve/DriveCurrentLimit"), LiveRanges.max("Swerve/DriveCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("SwerveConstants.DRIVE_CURRENT_LIMIT")
            .describe("How much current each drive motor may pull. Lower it if the robot "
                    + "browns out, trips breakers or cooks a motor while shoving; raise it if "
                    + "the robot cannot get out of its own way. Type the final number "
                    + "into the constant; the build updates PathPlanner. Takes effect the next time the "
                    + "robot is disabled.")
            .build());
    private final LoggedTunableNumber turnCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Swerve/SteerCurrentLimit", Resolved.Swerve.steerCurrentLimit())
            .label("Steering: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Swerve/SteerCurrentLimit"), LiveRanges.max("Swerve/SteerCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("SwerveConstants.TURN_STATOR_CURRENT_LIMIT")
            .describe("How much current each steering motor may pull. Lower it if a steering "
                    + "motor gets hot from grinding against a jammed wheel. Takes effect the "
                    + "next time the robot is disabled.")
            .build());

    // Last commanded module setpoints (autologged each loop; updated in runVelocity).
    @AutoLogOutput(key = "Swerve/ModuleSetpoints")
    private SwerveModuleState[] moduleSetpoints = new SwerveModuleState[0];
    @AutoLogOutput(key = "Swerve/ModuleSetpointsOptimized")
    private SwerveModuleState[] moduleSetpointsOptimized = new SwerveModuleState[0];

    // Loops with no drive command after which a moving robot is stopped. Not 1:
    // between two steps of an auto there can be a loop with no command, and
    // stopping there would make a chain of paths stutter. 3 loops are 60 ms.
    private static final int LOOPS_WITHOUT_COMMAND = 3;
    // True while the last command told the wheels to move, and how many loops ago
    // that command came.
    private boolean commandedToMove = false;
    private int loopsSinceCommand = 0;

    // Measured states/speeds, cached ONCE per loop at the end of periodic(): they
    // derive purely from inputs refreshed there, yet are re-read 5+ times per loop
    // (autolog annotations, Dashboard, RobotState, PathPlanner, aiming, vision
    // gating) - recomputing kinematics + allocating for each read is pure waste.
    private SwerveModuleState[] cachedModuleStates = {
        new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState()};
    private ChassisSpeeds cachedSpeeds = new ChassisSpeeds();

    public Swerve(GyroIO gyroIO, ModuleIO flIO, ModuleIO frIO, ModuleIO blIO, ModuleIO brIO) {
        this(gyroIO, SwerveCalibration.boot(), flIO, frIO, blIO, brIO);
    }

    /**
     * Builds the drivetrain with a given calibration. The robot uses the
     * five-argument constructor, which loads what this robot booted with
     * ({@link SwerveCalibration#boot()}); tests pass one of their own.
     */
    public Swerve(GyroIO gyroIO, SwerveCalibration.Status bootCalibration,
            ModuleIO flIO, ModuleIO frIO, ModuleIO blIO, ModuleIO brIO) {
        this.gyroIO = gyroIO;
        modules[0] = new Module(flIO, 0);
        modules[1] = new Module(frIO, 1);
        modules[2] = new Module(blIO, 2);
        modules[3] = new Module(brIO, 3);

        // The IOs already wrote the offsets and inversions into the devices; a
        // module missing any of them refuses the whole drivetrain until it is
        // measured.
        calibration = bootCalibration;
        refuseUnlessCalibrated();
        if (calibration.refusesAny()) {
            DriverStation.reportError("[Swerve] " + calibration.refusal(), false);
        }

        poseEstimator = new SwerveDrivePoseEstimator(
            kinematics, rawGyroRotation, getModulePositions(), new Pose2d(),
            VecBuilder.fill(ODOMETRY_STD_DEV, ODOMETRY_STD_DEV, ODOMETRY_STD_DEV), VecBuilder.fill(0.9, 0.9, 0.9));
        odometryOnly = new SwerveDriveOdometry(kinematics, rawGyroRotation, getModulePositions());

        configureAutoBuilder();

        sysId = new SysIdRoutine(
            new SysIdRoutine.Config(null, Volts.of(SwerveConstants.SYSID_STEP_VOLTS),
                Seconds.of(SwerveConstants.SYSID_TIMEOUT_SEC),
                state -> Logger.recordOutput("Swerve/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(voltage -> runCharacterization(voltage.in(Volts)), null, this));

        // Start high-frequency odometry sampling. No-op unless a real Kraken
        // module or the Pigeon registered signals (i.e. not in SIM/REPLAY/NEO-only).
        PhoenixOdometryThread.getInstance().start();
    }

    /**
     * PathPlanner's model of this robot, built from the resolved hardware rather
     * than read from deploy/pathplanner/settings.json, so a motor or module swap
     * in Constants reaches the path follower with no GUI edit. The build writes
     * the same numbers into settings.json for the GUI's previews
     * (syncPathPlannerSettings), and PathPlannerSettingsSyncTest checks the two
     * agree.
     */
    public static RobotConfig pathPlannerConfig() {
        ModuleConfig module = new ModuleConfig(
            Resolved.Swerve.wheelRadiusMeters(),
            Resolved.Swerve.maxLinearSpeedMps(),
            SwerveConstants.WHEEL_COF,
            Resolved.Swerve.driveDcMotor(1).withReduction(Resolved.Swerve.driveGearRatio()),
            Resolved.Swerve.driveCurrentLimit(),
            1);
        return new RobotConfig(
            SwerveConstants.ROBOT_MASS_KG, Resolved.Swerve.robotMoi(), module, SwerveConstants.MODULE_TRANSLATIONS);
    }

    private void configureAutoBuilder() {
        try {
            RobotConfig config = pathPlannerConfig();
            AutoBuilder.configure(
                this::getPose,
                this::resetPose,
                this::getRobotRelativeSpeeds,
                (speeds, feedforwards) -> runVelocity(speeds, feedforwards), // wheel-force FF applied per module
                new PPHolonomicDriveController(
                    new PIDConstants(AutoConstants.TRANSLATION_kP, AutoConstants.TRANSLATION_kI, AutoConstants.TRANSLATION_kD),
                    new PIDConstants(AutoConstants.ROTATION_kP, AutoConstants.ROTATION_kI, AutoConstants.ROTATION_kD)) {
                    @Override
                    public ChassisSpeeds calculateRobotRelativeSpeeds(Pose2d pose, PathPlannerTrajectoryState target) {
                        return super.calculateRobotRelativeSpeeds(limitPathError(pose, target.pose), target);
                    }
                },
                config,
                // The ONE alliance-flip answer (latched; see AllianceFlipUtil) -
                // never a second hand-written supplier.
                AllianceFlipUtil::shouldFlip,
                this);
        } catch (Exception ex) {
            DriverStation.reportError("Failed to build the PathPlanner config and configure AutoBuilder", ex.getStackTrace());
        }
    }

    /** The pose for the path controller: never so far from the target that the correction would
     *  be faster than {@link AutoConstants#MAX_PATH_CORRECTION_MPS}. */
    private static Pose2d limitPathError(Pose2d pose, Pose2d target) {
        Translation2d error = pose.getTranslation().minus(target.getTranslation());
        double share = AutoConstants.MAX_PATH_CORRECTION_MPS / (AutoConstants.TRANSLATION_kP * error.getNorm());
        return share < 1.0
            ? new Pose2d(target.getTranslation().plus(error.times(share)), pose.getRotation()) : pose;
    }

    /** Refresh IO, update odometry from every high-frequency sample, log. Called each loop. */
    @Override
    public void periodic() {
        // Read all IO under the odometry lock so the sampling thread can't enqueue
        // a new sample while we drain the queues.
        PhoenixOdometryThread.odometryLock.lock();
        try {
            gyroIO.updateInputs(gyroInputs);
            for (Module module : modules) {
                module.periodic();
            }
        } finally {
            PhoenixOdometryThread.odometryLock.unlock();
        }
        Logger.processInputs("Swerve/Gyro", gyroInputs);

        calibrationPeriodic();

        // Live tuning, pushed to all four modules at once. Non-short-circuit OR so
        // every tunable's change edge is consumed each loop; see
        // TUNING-PROTOCOL.md for why "||" would drop edits. Re-applying a config
        // does not command motion.
        if (driveKs.hasChanged() | driveKv.hasChanged() | driveKa.hasChanged() | driveKp.hasChanged()) {
            for (Module module : modules) {
                module.setDriveGains(driveKs.get(), driveKv.get(), driveKa.get(), driveKp.get());
            }
        }
        if (turnKp.hasChanged() | turnKd.hasChanged()) {
            for (Module module : modules) {
                module.setTurnGains(turnKp.get(), turnKd.get());
            }
        }
        // Declared unsafeWhileEnabled, so these two only ever report a change
        // while the robot is DISABLED; the edit is held until then.
        if (driveCurrentLimit.hasChanged()) {
            for (Module module : modules) {
                module.setDriveCurrentLimit(driveCurrentLimit.get());
            }
        }
        if (turnCurrentLimit.hasChanged()) {
            for (Module module : modules) {
                module.setTurnCurrentLimit(turnCurrentLimit.get());
            }
        }

        // Feed the pose estimator with EVERY odometry sample gathered this loop
        // (many per loop on Kraken via the thread; one per loop on NEO/sim).
        int sampleCount = modules[0].getOdometryTimestamps().length;
        for (int m = 1; m < 4; m++) {
            sampleCount = Math.min(sampleCount, modules[m].getOdometryTimestamps().length);
        }
        odometryReplay.nextLoop();
        for (int m = 0; m < 4; m++) {
            if (modules[m].hasDriveRestarted()) {
                takeBackStep(m);
            }
        }
        boolean gyroAnswers = gyroInputs.connected && gyroInputs.odometryYawPositions.length > 0;
        if (gyroInputs.restarted && gyroSeen) {
            noteGyroRestart();
        }
        // In the loop in which the gyro comes back (or has jumped) the wheels still count,
        // so both can be compared at the same moment below.
        boolean gyroReturns = gyroAnswers && loopsWithoutGyro == 0
            && (!usingGyro || apartFromGyroDeg() > SwerveConstants.GYRO_STEP_DEG);
        boolean useGyro = gyroAnswers && loopsWithoutGyro == 0 && !gyroReturns;
        wheelsKnow = areModulesConnected() && (wheelsKnow || useGyro);
        if (gyroSeen && !usingGyro && !areModulesConnected()) {
            tagsApartDeg.clear(); // nobody counts now, so only what the tags say after this is news
        }
        if (useGyro) {
            sampleCount = Math.min(sampleCount, gyroInputs.odometryYawPositions.length);
        }
        double[] sampleTimestamps = modules[0].getOdometryTimestamps();
        for (int i = 0; i < sampleCount; i++) {
            SwerveModulePosition[] positions = new SwerveModulePosition[4];
            for (int m = 0; m < 4; m++) {
                positions[m] = new SwerveModulePosition(
                    modules[m].getOdometryDrivePositionsRad()[i] * Resolved.Swerve.wheelRadiusMeters(),
                    modules[m].getOdometryTurnPositions()[i]);
            }
            // What the wheels alone say about the turn since the last sample.
            SwerveModulePosition[] deltas = new SwerveModulePosition[4];
            double[] doubtful = doubtfulMeters;
            doubtfulMeters = new double[4];
            boolean inDoubt = false;
            for (int m = 0; m < 4; m++) {
                deltas[m] = new SwerveModulePosition(
                    positions[m].distanceMeters - lastModulePositions[m].distanceMeters, positions[m].angle);
                doubtful[m] += modules[m].getOdometryDoubtfulMeters()[i];
                inDoubt |= doubtful[m] != 0.0;
            }
            if (inDoubt) {
                odometryReplay.doubt(odometryState(), sampleTimestamps[i]);
            }
            Rotation2d wheelTurn = new Rotation2d(kinematics.toTwist2d(deltas).dtheta);
            wheelRotation = wheelRotation.plus(wheelTurn);
            if (useGyro) {
                // The gyro may queue MORE samples per loop than the modules (NEO
                // modules produce one per loop, the gyro's thread now and then two). Align
                // from the NEWEST samples so current wheel positions pair with
                // current yaw rather than a stale one.
                int gyroCount = gyroInputs.odometryYawPositions.length;
                Rotation2d yaw = gyroInputs.odometryYawPositions[gyroCount - sampleCount + i];
                rawGyroRotation = yaw.plus(gyroOffset);
                odometryReplay.step(deltas, doubtful, yaw);
            } else {
                rawGyroRotation = rawGyroRotation.plus(wheelTurn);
                odometryReplay.step(deltas, doubtful, null);
            }
            lastModulePositions = positions;
            updatePoses(sampleTimestamps[i]);
        }
        // A module can have more samples than the others. Their distance comes in the next loop.
        for (int m = 0; m < 4; m++) {
            double[] doubtful = modules[m].getOdometryDoubtfulMeters();
            for (int i = sampleCount; i < doubtful.length; i++) {
                doubtfulMeters[m] += doubtful[i];
            }
        }

        if (gyroReturns) {
            takeBackGyro();
            if (sampleCount > 0) { // so that the pose has the right heading in this loop already
                updatePoses(sampleTimestamps[sampleCount - 1]);
                odometryReplay.headingIntoPose();
            }
        }
        if (gyroAnswers && loopsWithoutGyro > 0) {
            loopsWithoutGyro--;
            headingSetWithoutGyro = false;
            gyroOffset = rawGyroRotation.minus(newestGyroYaw()); // so it goes on from this heading
            odometryReplay.gyroFollowsHeading(newestGyroYaw());
        }
        // One loop without a sample is no dropout: the wheels fill it, and nobody has to know.
        if (usingGyro && !gyroInputs.connected) {
            tagsApartDeg.clear(); // what the tags said before is no news when the gyro comes back
        }
        usingGyro = gyroInputs.connected && (usingGyro || gyroAnswers);
        odometryReplay.rememberHeading();
        headingOverWheels.addLast(rawGyroRotation.minus(wheelRotation));
        if (headingOverWheels.size() > LOOPS_TO_REMEMBER) {
            headingOverWheels.removeFirst();
        }
        // The gyro does not know the field: after the robot code starts, somebody has to say
        // where "forward" is. An auto or the tags do that too.
        forwardNotSetAlert.set(DriverStation.isEnabled() && !headingSet);

        // Refresh the once-per-loop measured-state caches, then publish the
        // estimate for anything that reads the global RobotState.
        SwerveModuleState[] states = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getState();
        }
        cachedModuleStates = states;
        cachedSpeeds = kinematics.toChassisSpeeds(states);
        RobotState.getInstance().update(getPose(), cachedSpeeds);

        // Nobody drives any more: stop (see the class comment). A robot that was
        // told to stand still, X-lock included, is left alone.
        loopsSinceCommand++;
        if (commandedToMove && loopsSinceCommand >= LOOPS_WITHOUT_COMMAND) {
            stop();
        }
    }

    /** Moves both poses to the wheel positions and the heading of now. */
    private void updatePoses(double time) {
        poseEstimator.updateWithTime(time, rawGyroRotation, lastModulePositions);
        odometryOnly.update(rawGyroRotation, lastModulePositions);
        headingInPose = rawGyroRotation;
    }

    /** Every method that drives the wheels calls this, so periodic() knows somebody still drives. */
    private void noteCommand(boolean moves) {
        commandedToMove = moves;
        loopsSinceCommand = 0;
    }

    // ------------------------------------------------------------------
    // Swerve calibration (see SwerveCalibration)
    // ------------------------------------------------------------------
    private void calibrationPeriodic() {
        // periodic() has just read every module, so values written last loop
        // are now in the inputs.
        if (calibrationReleasePending && calibrationRoutine.step() == Routine.Step.IDLE) {
            calibrationReleasePending = false;
            refuseUnlessCalibrated();
        }
        boolean next = calibrationNext.get();
        boolean cancel = calibrationCancel.get();
        // A button is a request, not a state: clear it once read. Never while
        // replaying, where the logged presses are the input.
        if (!Logger.hasReplaySource()) {
            if (next) {
                calibrationNext.set(false);
            }
            if (cancel) {
                calibrationCancel.set(false);
            }
        }
        String gate = SwerveCalibration.gate(calibration.enforced(),
            DriverStation.isEnabled(),
            DriverStation.isFMSAttached(),
            DriverStation.isTest());
        Routine.Reading[] now = new Routine.Reading[4];
        for (int i = 0; i < 4; i++) {
            now[i] = modules[i].calibrationReading();
        }

        // Before the routine runs, so a run started this loop is not overwritten.
        applyPendingCalibrationIfDisabled();
        Routine.Action action = calibrationRoutine.update(gate, next, cancel, now);
        switch (action) {
            case ENTER:
                // Measure with nothing in the way: coast so the wheels turn by
                // hand, offsets at 0 so the encoder reads raw, and both
                // inversions off so each motor reports its own direction.
                setCalibrationRefuses(true);
                for (Module module : modules) {
                    module.setMeasuring(true);
                    module.setCalibration(0.0, false, false);
                }
                setBrakeMode(false);
                break;
            case FINISH:
                finishCalibration(calibrationRoutine.result());
                break;
            case ABORT:
                // Written below if the robot is disabled (Cancel), otherwise
                // on the first disabled loop (the gate was lost to an enable);
                // the modules stay refused until then.
                calibrationApplyPending = true;
                break;
            default:
                break;
        }
        applyPendingCalibrationIfDisabled();
        if (next || cancel || action != Routine.Action.NONE) {
            String line = "[Swerve] " + calibrationRoutine.prompt();
            System.out.println(line);
            DriverStation.reportWarning(line, false);
        }
        Logger.recordOutput("SwerveCalibration/Step", calibrationRoutine.step().name());
        Logger.recordOutput("SwerveCalibration/Prompt", calibrationRoutine.prompt());
        updateRefusal();
        Logger.processInputs("Swerve/Refusal", refusal);
        if (refusal.refused != isDriveRefused()) { // only in replay: do what the robot did
            for (Module module : modules) {
                module.setRefused(refusal.refused);
            }
        }
        Logger.recordOutput("SwerveCalibration/DriveRefused", isDriveRefused());
    }

    private void applyPendingCalibrationIfDisabled() {
        if (calibrationApplyPending && !DriverStation.isEnabled()) {
            calibrationApplyPending = false;
            applyCalibration();
        }
    }

    /** Stores a finished run, applies it, and prints the paste-ready lines. */
    private void finishCalibration(Routine.Result result) {
        List<String> lines = new ArrayList<>();
        if (result.measured().isEmpty()) {
            // A run that measured nothing is a failed run, not a calibration:
            // keep whatever the robot had.
            lines.add("Nothing was measured, so nothing was stored and the old calibration stays.");
        } else {
            SwerveCalibration.Stored stored = SwerveCalibration.storedForThisRobot(
                result.measured(), Instant.now().toString(), BuildConstants.GIT_SHA);
            SwerveCalibration.Stored earlier = SwerveCalibration.load(SwerveCalibration.operatingFile()).stored();
            String problem = SwerveCalibration.write(SwerveCalibration.operatingFile(), stored);
            calibrationWriteProblem = problem.isEmpty() ? ""
                : problem + " The new calibration applies until the code restarts, and is then lost.";
            calibration = SwerveCalibration.forThisRobot(true, new SwerveCalibration.Loaded(stored, ""));
            lines.add(problem.isEmpty() ? "Stored in " + SwerveCalibration.operatingFile() + "." : calibrationWriteProblem);
            lines.add("To pin these in source control, paste over SwerveConstants:");
            for (Corner c : Corner.values()) {
                SwerveCalibration.Measured m = result.measured().get(c);
                if (m != null) {
                    lines.add(SwerveCalibration.pasteLine(c, c.config(), m, stored.driveFamily()));
                }
            }
            List<String> gone = new ArrayList<>();
            for (Corner c : Corner.values()) {
                if (problem.isEmpty() && earlier != null && earlier.modules().containsKey(c) && !result.measured().containsKey(c)) {
                    gone.add(c.name());
                }
            }
            if (!gone.isEmpty()) {
                lines.add("The numbers that an earlier run stored for " + String.join(", ", gone)
                    + " are gone. Run the routine again before you drive.");
            }
        }
        lines.addAll(result.notMeasured());
        lines.add("Before the robot drives on the floor: put it on blocks, enable teleop, and push the stick forward "
            + "a little. All four wheels must point forward and roll forward. The routine cannot see a robot that was "
            + "pushed backward.");
        if (!calibration.warning().isEmpty()) {
            lines.add(calibration.warning());
        }
        applyCalibration();
        for (String line : lines) {
            System.out.println("[Swerve] " + line);
        }
        DriverStation.reportWarning("[Swerve] " + String.join(" ", lines), false);
        Logger.recordOutput("SwerveCalibration/PasteLines", lines.toArray(String[]::new));
    }

    /**
     * Writes what each module runs with into its devices. Only while disabled.
     * Every module stays refused until the next periodic() has read the devices
     * with these values; then the drive is refused only if a module is incomplete.
     */
    private void applyCalibration() {
        setCalibrationRefuses(true);
        String[] applied = new String[4];
        for (Corner c : Corner.values()) {
            SwerveCalibration.Applied a = calibration.module(c);
            Module module = modules[c.ordinal()];
            module.setMeasuring(false);
            module.setCalibration(a.deviceOffset(), a.deviceDriveInverted(), a.deviceTurnInverted());
            applied[c.ordinal()] = c.name() + ": " + a.describe();
        }
        calibrationReleasePending = true;
        setBrakeMode(true);
        Logger.recordOutput("SwerveCalibration/Applied", applied);
    }

    /**
     * Refuses all four modules when any one of them is missing a value: a robot
     * on three wheels with the fourth at neutral is not a
     * robot that drives correctly, and one wheel that missed a calibration run
     * must not leave the other three driving.
     */
    private void refuseUnlessCalibrated() {
        setCalibrationRefuses(calibration.refusesAny());
    }

    private void setCalibrationRefuses(boolean refuses) {
        calibrationRefuses = refuses;
        updateRefusal();
    }

    /** All four modules drive, or none: refused by the calibration, or by a device that is not set up. */
    private void updateRefusal() {
        refusal.refused = calibrationRefuses || !getDeviceProblem().isEmpty();
        for (Module module : modules) {
            module.setRefused(refusal.refused);
        }
    }

    /** Which module is not set up and why, or "". */
    private String getDeviceProblem() {
        for (Corner c : Corner.values()) {
            String problem = modules[c.ordinal()].problem();
            if (!problem.isEmpty()) {
                return "Swerve will not drive. " + c.name() + ": " + problem + ". Check its power and CAN wiring. "
                    + "The robot tries again while it is disabled.";
            }
        }
        return "";
    }

    /** True while the drive is refused (a module is uncalibrated or not set up, or the routine is running). */
    public boolean isDriveRefused() {
        for (Module module : modules) {
            if (module.isRefused()) {
                return true;
            }
        }
        return false;
    }

    /** The HIGH alert's text, or "" when every module may drive. */
    public String getCalibrationRefusal() {
        if (calibrationApplyPending) {
            return "Swerve will not drive. " + SwerveCalibration.ROUTINE + " stopped while the robot was enabled; "
                + "disable the robot so the modules get their calibration back.";
        }
        if (calibrationRoutine.step() != Routine.Step.IDLE) {
            return "";
        }
        return calibration.refusal().isEmpty() ? getDeviceProblem() : calibration.refusal();
    }

    /** The MEDIUM alert's text (a measured value that looks wrong or is not used, or a file that was not written), or "". */
    public String getCalibrationWarning() {
        return String.join(" ", List.of(calibration.warning(), calibrationWriteProblem).stream()
            .filter(t -> !t.isEmpty()).toList());
    }

    // ------------------------------------------------------------------
    // Driving
    // ------------------------------------------------------------------
    /** Drive with robot-relative chassis speeds (used by teleop + simple callers). */
    public void runVelocity(ChassisSpeeds speeds) {
        runVelocity(speeds, null);
    }

    /**
     * Drive with robot-relative chassis speeds plus PathPlanner's per-module
     * wheel-force feedforwards (null = none). This is the ONE actuation funnel -
     * teleop, autos, and pathfinding all pass through here.
     */
    public void runVelocity(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
        // A NaN/infinite component would silently latch every module controller
        // into an unrecoverable state - stop instead, loudly.
        if (!Double.isFinite(speeds.vxMetersPerSecond) || !Double.isFinite(speeds.vyMetersPerSecond)
                || !Double.isFinite(speeds.omegaRadiansPerSecond)) {
            DriverStation.reportError("[Swerve] non-finite ChassisSpeeds commanded - stopping", false);
            speeds = new ChassisSpeeds();
            feedforwards = null;
        }
        // Malformed feedforward arrays (wrong backend config, PathPlanner edge
        // cases) degrade to no-FF instead of an index crash mid-path.
        if (feedforwards != null
                && (feedforwards.robotRelativeForcesXNewtons().length < 4
                    || feedforwards.robotRelativeForcesYNewtons().length < 4)) {
            feedforwards = null;
        }
        noteCommand(feedforwards != null || speeds.vxMetersPerSecond != 0.0
            || speeds.vyMetersPerSecond != 0.0 || speeds.omegaRadiansPerSecond != 0.0);
        ChassisSpeeds discrete = ChassisSpeeds.discretize(speeds, Constants.LOOP_PERIOD_SECS);
        SwerveModuleState[] setpoints = kinematics.toSwerveModuleStates(discrete);
        SwerveDriveKinematics.desaturateWheelSpeeds(setpoints, Resolved.Swerve.maxLinearSpeedMps());
        SwerveModuleState[] optimized = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            Translation2d wheelForce = feedforwards == null ? Translation2d.kZero
                : new Translation2d(
                    feedforwards.robotRelativeForcesXNewtons()[i],
                    feedforwards.robotRelativeForcesYNewtons()[i]);
            optimized[i] = modules[i].runSetpoint(setpoints[i], wheelForce);
        }
        moduleSetpoints = setpoints;
        moduleSetpointsOptimized = optimized;
    }

    /** Drive with field-relative chassis speeds (used by teleop). */
    public void driveFieldRelative(ChassisSpeeds fieldRelative) {
        runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelative, getRotation()));
    }

    /** Stop all motion. */
    public void stop() {
        runVelocity(new ChassisSpeeds());
    }

    /** X-lock: point the wheels toward the center so the robot resists pushing. */
    public void stopWithX() {
        noteCommand(false);
        SwerveModuleState[] setpoints = new SwerveModuleState[4];
        SwerveModuleState[] optimized = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            setpoints[i] = new SwerveModuleState(0.0, SwerveConstants.MODULE_TRANSLATIONS[i].getAngle());
            optimized[i] = modules[i].runSetpoint(setpoints[i]);
        }
        moduleSetpoints = setpoints;
        moduleSetpointsOptimized = optimized;
    }

    // ------------------------------------------------------------------
    // SysId (drive characterization)
    // ------------------------------------------------------------------
    public void runCharacterization(double volts) {
        noteCommand(volts != 0.0);
        for (Module module : modules) {
            module.runCharacterization(volts);
        }
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) { return limitDistance(sysId.quasistatic(direction)); }
    public Command sysIdDynamic(SysIdRoutine.Direction direction) { return limitDistance(sysId.dynamic(direction)); }

    /** Ends a SysId test once any wheel has rolled SYSID_MAX_DISTANCE_METERS. */
    private Command limitDistance(Command test) {
        double[] start = new double[4];
        return test
            .beforeStarting(() -> {
                for (int i = 0; i < 4; i++) {
                    start[i] = modules[i].getPositionMeters();
                }
            })
            .until(() -> {
                for (int i = 0; i < 4; i++) {
                    if (Math.abs(modules[i].getPositionMeters() - start[i]) >= SwerveConstants.SYSID_MAX_DISTANCE_METERS) {
                        return true;
                    }
                }
                return false;
            });
    }

    // ------------------------------------------------------------------
    // State + odometry
    // ------------------------------------------------------------------
    @AutoLogOutput(key = "Swerve/Pose")
    public Pose2d getPose() { return poseEstimator.getEstimatedPosition(); }
    public Rotation2d getRotation() { return getPose().getRotation(); }

    /**
     * Moves the believed position by this much, and keeps the heading. The robot itself does
     * not move. For corrections by vision, so the wheel-only pose stays as it is.
     */
    public void shiftPose(Translation2d shift) { shiftPose(shift, Double.NaN); }

    /**
     * @param part how much of the way to the right place this is, 0 to 1. When a drive motor
     *             reports a restart later, only the rest of its wrong step is taken out.
     */
    public void shiftPose(Translation2d shift, double part) {
        Pose2d pose = getPose();
        Pose2d shifted = new Pose2d(pose.getTranslation().plus(shift), pose.getRotation());
        odometryReplay.shifted(pose, shifted, part, 0.0);
        poseEstimator.resetPosition(rawGyroRotation, lastModulePositions, shifted);
        headingInPose = rawGyroRotation;
    }

    public void resetPose(Pose2d pose) {
        odometryReplay.forget(); // the new pose is right as it is, so a late restart report must not move it
        setPose(pose);
    }

    private void setPose(Pose2d pose) {
        headingSet = true;
        headingSetWithoutGyro |= !usingGyro;
        headingOverWheels.clear(); // a gyro restart must not go back behind this
        setPoses(pose, pose);
    }

    private void setPoses(Pose2d pose, Pose2d wheelOnlyPose) {
        poseEstimator.resetPosition(rawGyroRotation, lastModulePositions, pose);
        odometryOnly.resetPosition(rawGyroRotation, lastModulePositions, wheelOnlyPose);
        headingInPose = rawGyroRotation;
    }

    private OdometryReplay.State odometryState() {
        return new OdometryReplay.State(rawGyroRotation, gyroOffset, wheelRotation, headingOverWheels,
            getPose(), odometryOnly.getPoseMeters(), headingInPose);
    }

    /** A drive motor says that it restarted. If its wrong count came earlier, that is taken out again. */
    private void takeBackStep(int module) {
        OdometryReplay.State state = odometryState();
        if (!odometryReplay.takeBack(module, state)) {
            return;
        }
        modules[module].noteStepTakenBack();
        rawGyroRotation = state.heading;
        gyroOffset = state.gyroOffset;
        wheelRotation = state.wheelRotation;
        headingOverWheels.clear();
        headingOverWheels.addAll(state.headingOverWheels);
        setPoses(state.pose, state.wheelOnlyPose);
        poseRepairs++;
    }

    /** How often a late restart report has moved the pose. What the tags said about the pose before is then out of date. */
    public int getPoseRepairs() { return poseRepairs; }

    /**
     * Zero the heading so the robot's current facing becomes the DRIVER's
     * "forward". Poses live in the blue-origin field frame, where a red-alliance
     * driver facing downfield is at 180 deg - zeroing to blue-frame 0 on red
     * would put the pose (and MegaTag2) 180 deg off.
     */
    public void zeroHeading() {
        Rotation2d fieldForward = AllianceFlipUtil.apply(Rotation2d.kZero);
        // The pose estimator remembers the offset to the gyro, so the gyro itself
        // is left alone and no CAN message has to arrive for this to work.
        odometryReplay.headingWasSet(fieldForward);
        setPose(new Pose2d(getPose().getTranslation(), fieldForward));
        gyroCameBackAlert.set(false);
    }

    /** Wheel-odometry-only pose (no vision). Logged for vision-divergence triage. */
    @AutoLogOutput(key = "Swerve/OdometryOnlyPose")
    public Pose2d getOdometryOnlyPose() {
        return odometryOnly.getPoseMeters();
    }

    /** Distance (m) between the fused estimate and pure wheel odometry. */
    @AutoLogOutput(key = "Swerve/VisionDivergenceMeters")
    public double getVisionDivergenceMeters() {
        return getPose().getTranslation().getDistance(odometryOnly.getPoseMeters().getTranslation());
    }

    /**
     * The gyro answers again, or its angle has jumped. Normally it is right: it keeps
     * its angle as long as it has power, also when the CAN bus was gone, and also when
     * people carry the robot while the wheels stand still. Only a gyro that restarted is
     * wrong (see {@link #noteGyroRestart}), and one that was gone while somebody set the heading.
     *
     * <p>A gyro that did not report its restart is only suspected: when it is near 0, far
     * from the wheels, all wheels answered the whole time, and nobody can have carried the
     * robot because it is enabled.
     */
    private void takeBackGyro() {
        Rotation2d yaw = newestGyroYaw();
        boolean setMeanwhile = headingSetWithoutGyro || !usingGyro && tagsAgree();
        headingSetWithoutGyro = false;
        if (!gyroSeen) {
            // The first answer since the code started. A heading that is already set stays.
            gyroSeen = true;
            if (headingSet) {
                gyroOffset = rawGyroRotation.minus(yaw);
                odometryReplay.gyroFollowsHeading(yaw);
            } else {
                rawGyroRotation = yaw;
                odometryReplay.headingFromGyro(yaw);
            }
            return;
        }
        boolean freshStart = Math.abs(MathUtil.inputModulus(yaw.getDegrees(), -180.0, 180.0))
            <= SwerveConstants.GYRO_FRESH_START_DEG;
        if (freshStart && apartFromGyroDeg() > SwerveConstants.GYRO_STEP_DEG && wheelsKnow
                && DriverStation.isEnabled()) {
            gyroOffset = rawGyroRotation.minus(yaw);
            odometryReplay.gyroFollowsHeading(yaw);
            warnAboutGyro(true);
            return;
        }
        if (setMeanwhile) {
            // What the driver, an auto, or the tags said while it was gone is newer than its old angle.
            // The gyro knows the turn of the whole gap, but not how much of it came before that moment.
            gyroOffset = rawGyroRotation.minus(yaw);
            odometryReplay.gyroFollowsHeading(yaw);
            warnAboutGyro("The gyro was gone for a moment. The heading that was set meanwhile stays, and only the "
                + "wheels counted since then. Check the gyro's wires, and check that forward is still forward. If it is "
                + "not, point the robot away from the driver and press the left bumper.");
            return;
        }
        rawGyroRotation = yaw.plus(gyroOffset);
        odometryReplay.headingFromGyro(yaw);
        if (!usingGyro) { // it was gone, and not only one step ahead
            warnAboutGyro(false);
        }
    }

    /**
     * The gyro reports that it restarted, so its angle began at 0 again, and "forward" would
     * turn under the driver. The wrong angle may have been used already. So this goes back to
     * the heading from half a second ago, adds what the wheels have turned since, and lets
     * the wheels go on for {@link #LOOPS_WITHOUT_GYRO}.
     */
    private void noteGyroRestart() {
        if (loopsWithoutGyro == 0 && !headingOverWheels.isEmpty()) {
            rawGyroRotation = headingOverWheels.peekFirst().plus(wheelRotation);
            odometryReplay.headingFromMemory();
        }
        loopsWithoutGyro = LOOPS_WITHOUT_GYRO;
        warnAboutGyro(true);
    }

    private void warnAboutGyro(boolean restarted) {
        warnAboutGyro(restarted
            ? "The gyro restarted and forgot its angle. The heading now comes from the wheels and can be off: "
                + "point the robot away from the driver and zero the heading (left bumper). Check the gyro's wires."
            : "The gyro was gone for a moment and came back with its old angle. Check its wires, and check that "
                + "forward is still forward.");
    }

    private void warnAboutGyro(String text) {
        gyroCameBackAlert.setText(text);
        gyroCameBackAlert.set(true);
        DriverStation.reportWarning("[Swerve] " + gyroCameBackAlert.getText(), false);
    }

    private Rotation2d newestGyroYaw() {
        return gyroInputs.odometryYawPositions[gyroInputs.odometryYawPositions.length - 1];
    }

    /** How far the gyro is from the heading the pose uses now. */
    private double apartFromGyroDeg() {
        return Math.abs(newestGyroYaw().plus(gyroOffset).minus(rawGyroRotation).getDegrees());
    }

    /** True until somebody, an auto, or the tags have said where the robot faces, while it is enabled. */
    public boolean isForwardNotSet() { return forwardNotSetAlert.get(); }

    /** The warning after the gyro came back, or "". */
    public String gyroWarning() { return gyroCameBackAlert.get() ? gyroCameBackAlert.getText() : ""; }

    public boolean isGyroConnected() {
        return gyroInputs.connected;
    }

    /** True when every module's drive + steer motor is responding. */
    public boolean areModulesConnected() { return silentModules().isEmpty(); }

    /** The names of the modules with a drive or steer motor that does not answer. */
    public List<String> silentModules() {
        List<String> names = new ArrayList<>();
        for (Corner corner : Corner.values()) {
            if (!modules[corner.ordinal()].isConnected()) {
                names.add(corner.name());
            }
        }
        return names;
    }

    /** The names of the modules that get no power, because their steer motor restarted and has no angle yet. */
    public List<String> modulesWithoutSteerAngle() {
        List<String> names = new ArrayList<>();
        for (Corner corner : Corner.values()) {
            if (modules[corner.ordinal()].isSteerLost()) {
                names.add(corner.name());
            }
        }
        return names;
    }

    /** Measured chassis speeds, cached once per loop in {@link #periodic()}. */
    @AutoLogOutput(key = "Swerve/Speeds")
    public ChassisSpeeds getRobotRelativeSpeeds() {
        return cachedSpeeds;
    }

    /** Measured module states, cached once per loop in {@link #periodic()}. */
    @AutoLogOutput(key = "Swerve/ModuleStates")
    public SwerveModuleState[] getModuleStates() {
        return cachedModuleStates;
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    /** A doubt about the heading this big (radians) means: use the position only. */
    public static final double IGNORED_HEADING = 1e6;
    private static final double HEADING_AGREES_DEG = 3.0;
    private static final int FRAMES_TO_AGREE = 10;
    private final Deque<Double> tagsApartDeg = new ArrayDeque<>(); // tag heading minus pose heading, the newest last

    /**
     * Fuse a vision pose measurement (called by the Vision subsystem). WPILib's
     * pose estimator uses the FPGA timebase directly - no conversion needed.
     * ALL filtering (distance, bounds, staleness, rotation rate) happens in
     * {@link frc.robot.subsystems.vision.Vision}, where every rejection is
     * counted and named - nothing is silently dropped here.
     */
    public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
        if (!Double.isFinite(visionPose.getX()) || !Double.isFinite(visionPose.getY())
                || !Double.isFinite(visionPose.getRotation().getRadians())) {
            return; // one NaN would stay in the pose for good (Vision rejects it by name)
        }
        Pose2d before = getPose();
        poseEstimator.addVisionMeasurement(visionPose, timestampSeconds, stdDevs);
        // The estimator goes this part of the way to what the camera sees.
        boolean old = odometryReplay.isOlderThanTheStep(timestampSeconds);
        odometryReplay.shifted(before, getPose(), old ? 0.0 : ODOMETRY_STD_DEV / (ODOMETRY_STD_DEV + stdDevs.get(0, 0)),
            old ? 0.0 : ODOMETRY_STD_DEV / (ODOMETRY_STD_DEV + stdDevs.get(2, 0)));
        if (stdDevs.get(2, 0) >= IGNORED_HEADING) {
            return;
        }
        // One frame moves the heading only a little, and one noisy frame can agree by accident.
        // "Forward" is set when the last frames agree with the pose on average.
        tagsApartDeg.addLast(visionPose.getRotation().minus(getRotation()).getDegrees());
        if (tagsApartDeg.size() > FRAMES_TO_AGREE) {
            tagsApartDeg.removeFirst();
        }
        headingSet |= tagsAgree();
    }

    private boolean tagsAgree() {
        return tagsApartDeg.size() == FRAMES_TO_AGREE
            && Math.abs(tagsApartDeg.stream().mapToDouble(d -> d).average().orElseThrow()) <= HEADING_AGREES_DEG;
    }

    public void setBrakeMode(boolean enable) {
        for (Module module : modules) {
            module.setBrakeMode(enable);
        }
    }
}
