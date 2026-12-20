package frc.robot;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.Constants.LoggingConstants;
import frc.robot.Constants.LoggingConstants.Mode;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.Constants.SwerveConstants.ModuleMotor;
import frc.robot.Constants.VisionConstants;
import frc.robot.Constants.VisionConstants.Backend;
import frc.robot.Superstructure.SuperState;
import frc.robot.auto.AutoAction;
import frc.robot.auto.AutoComposer;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.TuningManifest;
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
import frc.robot.subsystems.endeffector.EndEffector;
import frc.robot.subsystems.endeffector.EndEffectorIO;
import frc.robot.subsystems.endeffector.EndEffectorIONeo;
import frc.robot.subsystems.endeffector.EndEffectorIOTalonFX;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIO;
import frc.robot.subsystems.indexer.IndexerIONeo;
import frc.robot.subsystems.indexer.IndexerIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.leds.LEDs;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIONeo;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.GyroIOPigeon2;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.ModuleIONeo;
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.ModuleIOTalonFX;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIONeo;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhoton;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.subsystems.wrist.WristIOTalonFX;

/**
 * Owns every subsystem, the {@link Superstructure} state machine, and the
 * controller polling that drives it.
 *
 * STATE-BASED (no Trigger bindings) + ADVANTAGEKIT IO. Each subsystem is built
 * with an IO chosen by {@link LoggingConstants#getMode()}:
 *   - REAL: the hardware IO ({@code XxxIOTalonFX} for Kraken or {@code XxxIONeo}
 *     for NEO - selected per mechanism by its {@code MOTOR_TYPE} constant, and for
 *     the swerve modules by {@link SwerveConstants#MODULE_MOTOR}).
 *   - SIM: the hardware IO (mechanisms advance physics inside it) / {@code ModuleIOSim}.
 *   - REPLAY: a no-op IO, so inputs come from the log.
 *
 * ================================ CONTROLS =================================
 * DRIVER (0): left/right stick drive+rotate (alliance-aware field-centric);
 *   A hold = X-lock brake; Left bumper = zero heading; (test) Back/Start + X/Y = SysId.
 * OPERATOR (1): A/B/Start = INTAKE/HOLD/IDLE; Y/X/Back (hold) = AIM/SHOOT/EJECT;
 *   D-pad down/left/up = SCORE_LOW/MID/HIGH; RB/LB = climber DEPLOY/CLIMB;
 *   left/right stick Y = MANUAL elevator/arm.
 * ===========================================================================
 */
public class RobotContainer {
    private final double MaxSpeed = SwerveConstants.MAX_LINEAR_SPEED_MPS;
    private final double MaxAngularRate = SwerveConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC;

    private final XboxController driver = new XboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);
    private final XboxController operator = new XboxController(OperatorConstants.OPERATOR_CONTROLLER_PORT);

    // ------------------------------------------------------------------
    // Subsystems (delete the ones you don't use)
    // ------------------------------------------------------------------
    public final Swerve swerve;
    private final Vision vision;
    private final Elevator elevator;
    private final Arm arm;
    private final Wrist wrist;
    private final Turret turret;
    private final Shooter shooter;
    private final Intake intake;
    private final Indexer indexer;
    private final EndEffector endEffector;
    private final Climber climber;
    private final Superstructure superstructure;
    private final LEDs leds;
    private final Dashboard dashboard;

    // Chooser of auto NAMES, not Commands: the selected name is logged (and
    // replayed) by AdvantageKit, and the command is built FRESH on every enable -
    // WPILib forbids re-composing or re-scheduling a composed Command instance.
    private final LoggedDashboardChooser<String> autoChooser;

    // The runtime-composable autonomous routine (see frc.robot.auto.AutoComposer).
    // It is an ADDITION to the chooser above, never a replacement: it contributes
    // exactly one more option, and only once somebody has actually composed
    // something, so a team that ignores it sees the chooser they saw before.
    private final AutoComposer autoComposer = new AutoComposer();
    private boolean composedOptionOffered = false;

    private boolean momentaryWasHeld = false;

    public RobotContainer() {
        Mode mode = LoggingConstants.getMode();
        boolean replay = mode == Mode.REPLAY;

        // ---- Drivetrain (AKit-native: gyro + 4 module IOs, chosen by mode) ----
        GyroIO gyroIO = (mode == Mode.REAL) ? new GyroIOPigeon2() : new GyroIO() {};
        swerve = new Swerve(gyroIO,
            makeModuleIO(mode, SwerveConstants.FRONT_LEFT),
            makeModuleIO(mode, SwerveConstants.FRONT_RIGHT),
            makeModuleIO(mode, SwerveConstants.BACK_LEFT),
            makeModuleIO(mode, SwerveConstants.BACK_RIGHT));

        // ---- Mechanisms (Kraken IO, NEO IO, or no-op REPLAY IO per MOTOR_TYPE) ----
        // BOTH vendor IOs carry their own physics sim (TalonFXSimState / SparkSim),
        // so SIM honors MOTOR_TYPE - "switch one constant to NEO" is exercised by
        // simulateJava and the tests, not shipped untested.
        elevator = new Elevator(replay ? new ElevatorIO() {}
            : Constants.ElevatorConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new ElevatorIONeo() : new ElevatorIOTalonFX());
        arm = new Arm(replay ? new ArmIO() {}
            : Constants.ArmConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new ArmIONeo() : new ArmIOTalonFX());
        wrist = new Wrist(replay ? new WristIO() {}
            : Constants.WristConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new WristIONeo() : new WristIOTalonFX());
        turret = new Turret(replay ? new TurretIO() {}
            : Constants.TurretConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new TurretIONeo() : new TurretIOTalonFX());
        shooter = new Shooter(replay ? new ShooterIO() {}
            : Constants.ShooterConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new ShooterIONeo() : new ShooterIOTalonFX());
        intake = new Intake(replay ? new IntakeIO() {}
            : Constants.IntakeConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new IntakeIONeo() : new IntakeIOTalonFX());
        indexer = new Indexer(replay ? new IndexerIO() {}
            : Constants.IndexerConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new IndexerIONeo() : new IndexerIOTalonFX());
        endEffector = new EndEffector(replay ? new EndEffectorIO() {}
            : Constants.EndEffectorConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new EndEffectorIONeo() : new EndEffectorIOTalonFX());
        climber = new Climber(replay ? new ClimberIO() {}
            : Constants.ClimberConstants.MOTOR_TYPE == Constants.MotorType.NEO ? new ClimberIONeo() : new ClimberIOTalonFX());

        // ---- Vision backend (one constant), REPLAY uses a no-op IO ----
        VisionIO visionIO;
        boolean trustTheta;
        if (replay) {
            visionIO = new VisionIO() {};
            trustTheta = VisionConstants.BACKEND == Backend.PHOTONVISION;
        } else if (VisionConstants.BACKEND == Backend.LIMELIGHT) {
            // MegaTag2 heading contract: while ENABLED the estimator's heading is
            // exactly gyro+offset (Vision structurally refuses to fuse LL theta),
            // so this supplier can never feed MT2 its own output. While DISABLED,
            // MT1 corrects the heading and MT2 is not consulted.
            visionIO = new VisionIOLimelight(() -> swerve.getRotation().getDegrees());
            trustTheta = false;
        } else {
            visionIO = new VisionIOPhoton();
            trustTheta = true;
        }
        vision = new Vision(swerve, visionIO, trustTheta);

        superstructure = new Superstructure(
            swerve, elevator, arm, wrist, turret, shooter, intake, indexer, endEffector, climber);

        // ADD a sensor for "has game piece" (see Sensors.java) and replace this
        // placeholder so the LEDs turn green when a piece is held.
        leds = new LEDs(() -> false, superstructure::isAiming);

        registerNamedCommands();
        autoChooser = new LoggedDashboardChooser<>("Auto Mode");
        autoChooser.addDefaultOption("None", "None");
        AutoBuilder.getAllAutoNames().stream().sorted()
            .forEach(name -> autoChooser.addOption(name, name));
        addChoreoAutos();

        dashboard = new Dashboard(swerve, vision, superstructure, elevator, arm, wrist, turret,
            shooter, intake, indexer, endEffector, climber, leds, autoComposer,
            this::getAutoPreviewPoses, this::getLastLoopMillis);
    }

    /** Builds one module's IO: hardware (Kraken/NEO per MODULE_MOTOR) on REAL,
     *  physics on SIM, no-op on REPLAY. */
    private static ModuleIO makeModuleIO(Mode mode, ModuleConfig cfg) {
        switch (mode) {
            case REAL:
                return SwerveConstants.MODULE_MOTOR == ModuleMotor.KRAKEN
                    ? new ModuleIOTalonFX(cfg) : new ModuleIONeo(cfg);
            case SIM:
                return new ModuleIOSim();
            default:
                return new ModuleIO() {};
        }
    }

    // ==================================================================
    // Per-loop updates (from Robot.robotPeriodic, all modes)
    // ==================================================================
    public void periodic() {
        // Publishes the tuning manifest, the lockout status flags, and the value
        // each tunable is ACTUALLY using (see TUNING-PROTOCOL.md). Runs FIRST so
        // /Tuning/_Status/Enabled and _Status/Writable describe the loop the
        // subsystems below are about to run, not the one before it. It only ever
        // publishes - nothing here reads a value back or drives a mechanism.
        TuningManifest.periodic();

        // The composed autonomous routine: read the request topic, check every step
        // against what this robot actually has, and publish the report a person
        // reads while the robot is DISABLED. That is the whole point of doing it
        // here rather than at an autonomous enable - a routine that is wrong must
        // say so before the match, not by sitting still during one. It publishes
        // and validates only; it schedules nothing and commands no mechanism.
        autoComposer.periodic(AutoComposer.OPTION_NAME.equals(autoChooser.get()));
        offerComposedOption();

        superstructure.periodic();

        elevator.periodic();
        arm.periodic();
        wrist.periodic();
        turret.periodic();
        shooter.periodic();
        intake.periodic();
        indexer.periodic();
        endEffector.periodic();
        climber.periodic();

        swerve.periodic();
        vision.periodic();
        leds.update();
        dashboard.update();
    }

    private double lastLoopMillis = 0.0;

    /** Called by Robot with the FULL loop duration (scheduler + periodic), ms. */
    public void recordLoopTime(double millis) {
        lastLoopMillis = millis;
    }

    /** Duration of the previous full robot loop (ms), for the overrun alert. */
    public double getLastLoopMillis() {
        return lastLoopMillis;
    }

    // ==================================================================
    // Teleop controller polling (from Robot.teleopPeriodic)
    // ==================================================================
    public void driveTeleop() {
        driveChassis();
        selectSuperstructureState();
    }

    private void driveChassis() {
        // Zero-heading is read (and handled) FIRST so the button edge is never
        // left latched by the arbitration early-return below and fired late.
        if (driver.getLeftBumperButtonPressed()) {
            swerve.zeroHeading();
        }

        // RADIAL (2-D) deadband on translation: a 45-degree push should not need
        // each axis independently past the threshold (per-axis deadbands square
        // off the stick response and make diagonals feel dead). Clamped to 1.0 -
        // a diagonal full-stick has hypot ~1.41 and must not command 141% speed.
        double xIn = -driver.getLeftY();
        double yIn = -driver.getLeftX();
        double magnitude = Math.min(1.0,
            MathUtil.applyDeadband(Math.hypot(xIn, yIn), OperatorConstants.TRANSLATION_DEADBAND));
        double direction = Math.atan2(yIn, xIn);
        double omegaIn = -deadband(driver.getRightX());
        boolean driverActive = magnitude != 0 || omegaIn != 0 || driver.getAButton();

        // ARBITRATION: if a scheduled command (AutoAlign's pathfind/DriveToPose)
        // owns the swerve, don't fight it with direct writes - unless the driver
        // moves a stick, which wins by canceling the command.
        Command owner = CommandScheduler.getInstance().requiring(swerve);
        if (owner != null) {
            if (!driverActive) {
                return;
            }
            owner.cancel();
        }

        // Field-centric, alliance-aware: on red the driver's "downfield" is -X.
        double invert = AllianceFlipUtil.shouldFlip() ? -1.0 : 1.0;
        double vx = Math.cos(direction) * magnitude * MaxSpeed * OperatorConstants.DRIVE_SPEED_SCALE * invert;
        double vy = Math.sin(direction) * magnitude * MaxSpeed * OperatorConstants.DRIVE_SPEED_SCALE * invert;
        double omega = omegaIn * MaxAngularRate * OperatorConstants.ROTATION_SPEED_SCALE;

        if (driver.getAButton()) {
            swerve.stopWithX();
        } else {
            swerve.driveFieldRelative(new ChassisSpeeds(vx, vy, omega));
        }
    }

    private void selectSuperstructureState() {
        // X while in a SCORE_* state is the RELEASE control (spit the piece once
        // the mechanisms have arrived), NOT momentary SHOOT.
        boolean scoreReleaseHeld = operator.getXButton() && superstructure.isScoreState();
        superstructure.setScoreRelease(scoreReleaseHeld);

        // Momentary AIM/SHOOT/EJECT (hold-to-run). Processed BEFORE the discrete
        // state buttons so a discrete press in the same loop as a momentary
        // release wins instead of being overwritten by the fall-back to HOLD.
        boolean shootHeld = operator.getXButton() && !scoreReleaseHeld;
        boolean momentaryHeld = operator.getYButton() || shootHeld || operator.getBackButton();
        if (operator.getYButton()) {
            superstructure.setState(SuperState.AIM);
        } else if (shootHeld) {
            superstructure.setState(SuperState.SHOOT);
        } else if (operator.getBackButton()) {
            superstructure.setState(SuperState.EJECT);
        } else if (momentaryWasHeld) {
            superstructure.setState(SuperState.HOLD);
        }
        momentaryWasHeld = momentaryHeld;

        if (operator.getAButtonPressed()) superstructure.setState(SuperState.INTAKE);
        if (operator.getBButtonPressed()) superstructure.setState(SuperState.HOLD);
        if (operator.getStartButtonPressed()) superstructure.setState(SuperState.IDLE);
        if (operator.getRightBumperButtonPressed()) superstructure.setState(SuperState.CLIMB_DEPLOY);
        if (operator.getLeftBumperButtonPressed()) superstructure.setState(SuperState.CLIMB);
        switch (operator.getPOV()) {
            case 180: superstructure.setState(SuperState.SCORE_LOW); break;
            case 270: superstructure.setState(SuperState.SCORE_MID); break;
            case 0:   superstructure.setState(SuperState.SCORE_HIGH); break;
            default: break;
        }

        double elevatorStick = -deadband(operator.getLeftY());
        double armStick = -deadband(operator.getRightY());
        superstructure.setManualInputs(elevatorStick, armStick);
        if (elevatorStick != 0 || armStick != 0) {
            superstructure.setState(SuperState.MANUAL);
        }
    }

    private static double deadband(double value) {
        return MathUtil.applyDeadband(value, OperatorConstants.TRANSLATION_DEADBAND);
    }

    // ==================================================================
    // Test-mode SysId (characterization; scheduled on the command scheduler).
    // DRIVER Back/Start + Y/X = drive SysId; OPERATOR Back/Start + Y/X =
    // elevator SysId (the mechanism characterization exemplar).
    // ==================================================================
    /** Called from Robot.testInit: the state machine releases every actuator. */
    public void setTestMode() {
        superstructure.setState(SuperState.TEST);
    }

    public void runTestMode() {
        // Read every button EDGE unconditionally so short-circuit evaluation can
        // never leave a stale press latched (a Y tap without the modifier would
        // otherwise fire SysId the next time the modifier alone was held).
        boolean driverY = driver.getYButtonPressed();
        boolean driverX = driver.getXButtonPressed();
        boolean operatorY = operator.getYButtonPressed();
        boolean operatorX = operator.getXButtonPressed();

        if (driver.getBackButton() && driverY) {
            CommandScheduler.getInstance().schedule(swerve.sysIdDynamic(Direction.kForward));
        } else if (driver.getBackButton() && driverX) {
            CommandScheduler.getInstance().schedule(swerve.sysIdDynamic(Direction.kReverse));
        } else if (driver.getStartButton() && driverY) {
            CommandScheduler.getInstance().schedule(swerve.sysIdQuasistatic(Direction.kForward));
        } else if (driver.getStartButton() && driverX) {
            CommandScheduler.getInstance().schedule(swerve.sysIdQuasistatic(Direction.kReverse));
        }

        if (operator.getBackButton() && operatorY) {
            CommandScheduler.getInstance().schedule(elevator.sysIdDynamic(Direction.kForward));
        } else if (operator.getBackButton() && operatorX) {
            CommandScheduler.getInstance().schedule(elevator.sysIdDynamic(Direction.kReverse));
        } else if (operator.getStartButton() && operatorY) {
            CommandScheduler.getInstance().schedule(elevator.sysIdQuasistatic(Direction.kForward));
        } else if (operator.getStartButton() && operatorX) {
            CommandScheduler.getInstance().schedule(elevator.sysIdQuasistatic(Direction.kReverse));
        }
    }

    // ==================================================================
    // Autonomous
    // ==================================================================
    /**
     * The named robot actions an autonomous routine can use, registered ONCE into
     * both places that need them: PathPlanner's {@code NamedCommands} (which a
     * {@code .auto} file references by name) and the {@link AutoComposer} catalog
     * (which a person composing a routine at an event picks from).
     *
     * <p>One list, deliberately. Two lists drift, and the failure when they do is a
     * step somebody was offered on a dashboard that the robot then reports as
     * unknown, or the reverse. Adding an action here adds it to both.
     */
    private void registerNamedCommands() {
        registerAction("Intake", "Deploy the intake and run the rollers to pick a piece up.",
            () -> setStateCommand(SuperState.INTAKE));
        registerAction("Hold", "Stow everything and hold the piece. The safe resting step.",
            () -> setStateCommand(SuperState.HOLD));
        registerAction("Aim", "Spin the shooter up and track the target WITHOUT firing.",
            () -> setStateCommand(SuperState.AIM));
        registerAction("Shoot", "Aim and fire as soon as the shooter is at speed and on target.",
            () -> setStateCommand(SuperState.SHOOT));
        registerAction("ScoreHigh", "Move the elevator, arm and wrist to the high scoring pose.",
            () -> setStateCommand(SuperState.SCORE_HIGH));
        registerAction("Idle", "Stop everything and stow. Nothing is held.",
            () -> setStateCommand(SuperState.IDLE));

        // Actions that take a NUMBER, which is the part a .auto file's named
        // commands cannot express and the reason the composer has its own catalog.
        // Every bound below is enforced by the robot in AutoAction.build, so a
        // routine asking to wait 900 seconds waits the maximum instead.
        autoComposer.register(AutoAction
            .named("Wait", "Sit still and do nothing before the next step.")
            .param("seconds", "seconds", 0.0, 15.0, 1.0,
                "How long to wait. Autonomous is only 15 seconds long, so this is the whole "
                    + "budget; half a second between two steps is usually plenty.")
            .build(params -> Commands.waitSeconds(params[0])));
        autoComposer.register(AutoAction
            .named("ShootFor", "Fire, keep feeding for a while, then go back to holding.")
            .param("seconds", "seconds", 0.0, 10.0, 1.0,
                "How long to keep feeding pieces. Longer than the shot needs just spends "
                    + "autonomous time standing still.")
            .build(params -> Commands.sequence(
                setStateCommand(SuperState.SHOOT),
                Commands.waitSeconds(params[0]),
                setStateCommand(SuperState.HOLD))));
    }

    /**
     * Registers one parameterless action under both names it needs.
     *
     * <p>{@code NamedCommands} gets a single instance, exactly as it did before
     * this method existed: PathPlanner wraps whatever it is handed in a fresh
     * wrapper on every lookup. The composer gets the FACTORY, because it builds a
     * new command on every autonomous enable and WPILib forbids reusing a composed
     * one.
     */
    private void registerAction(String name, String description, Supplier<Command> factory) {
        NamedCommands.registerCommand(name, factory.get());
        autoComposer.register(AutoAction.named(name, description).build(factory));
    }

    private Command setStateCommand(SuperState state) {
        return Commands.runOnce(() -> superstructure.setState(state));
    }

    /**
     * Builds the selected autonomous command. Robot calls this on EVERY autonomous
     * enable, so it returns a FRESH command each time - a Command that has been
     * composed once may never be composed or reused (WPILib throws). Reading the
     * selection via {@code autoChooser.get()} (the AdvantageKit-logged value)
     * keeps the choice - and the pose-seeding decision - deterministic in replay.
     */
    public Command getAutonomousCommand() {
        String selected = autoChooser.get();
        // Seed the starting pose ONLY when vision has NOT localized us recently. With
        // a fresh tag fix we keep the (accurate) vision pose and let the path
        // controller course-correct to the absolute final pose - so a slightly-off
        // placement still finishes on target. Without vision, fall back to the path's
        // nominal start pose. (The autos themselves no longer reset odometry:
        // "resetOdom": false in every .auto.)
        seedAutoStartPoseIfNeeded(selected);
        return buildAutoCommand(selected);
    }

    /**
     * Adds the composed-routine option to the chooser the first time a routine
     * exists, and never before.
     *
     * <p>This is what "a team that ignores this feature sees no difference at all"
     * means concretely: with nothing composed there is no extra option, so the
     * chooser lists exactly the {@code .auto} files and Choreo trajectories it
     * always did, and "None" is still the default.
     *
     * <p>The option is never removed once added, because a {@code SendableChooser}
     * cannot remove one and because a routine that broke must keep its option
     * visible: an option that vanished would hide the report explaining why. A
     * composed routine that is selected and invalid runs nothing and says so.
     */
    private void offerComposedOption() {
        if (composedOptionOffered || !autoComposer.hasRoutine()) {
            return;
        }
        composedOptionOffered = true;
        autoChooser.addOption(AutoComposer.OPTION_NAME, AutoComposer.OPTION_NAME);
    }

    /** Builds a fresh instance of the named auto ("Choreo: X", a PathPlanner auto, the
     *  composed routine, or "None").
     *  Package-private so RobotContainerTest can verify instances are never reused. */
    Command buildAutoCommand(String name) {
        if (name == null || name.equals("None")) {
            return Commands.none();
        }
        if (name.equals(AutoComposer.OPTION_NAME)) {
            // Fresh every enable, like every other branch here, and a command that
            // does nothing (plus a driver station error) when the routine is not
            // valid. It never throws, so it stays outside the try below.
            return autoComposer.getAutonomousCommand();
        }
        try {
            if (name.startsWith(CHOREO_PREFIX)) {
                return AutoBuilder.followPath(
                    PathPlannerPath.fromChoreoTrajectory(name.substring(CHOREO_PREFIX.length())));
            }
            return new PathPlannerAuto(name);
        } catch (Exception ex) {
            DriverStation.reportError("Failed to build auto '" + name + "'", ex.getStackTrace());
            return Commands.none();
        }
    }

    private void seedAutoStartPoseIfNeeded(String selected) {
        if (vision.hasRecentFix()) {
            return;
        }
        List<PathPlannerPath> paths = pathsForSelection(selected);
        if (paths.isEmpty()) {
            return;
        }
        PathPlannerPath first = AutoBuilder.shouldFlip() ? paths.get(0).flipPath() : paths.get(0);
        first.getStartingHolonomicPose().ifPresent(swerve::resetPose);
    }

    private void addChoreoAutos() {
        File choreoDir = new File(Filesystem.getDeployDirectory(), "choreo");
        File[] trajFiles = choreoDir.listFiles((dir, name) -> name.endsWith(".traj"));
        if (trajFiles == null) {
            return;
        }
        Arrays.sort(trajFiles);
        for (File file : trajFiles) {
            String name = file.getName().substring(0, file.getName().length() - ".traj".length());
            try {
                PathPlannerPath.fromChoreoTrajectory(name); // validate it parses before offering it
                autoChooser.addOption(CHOREO_PREFIX + name, CHOREO_PREFIX + name);
            } catch (Exception ex) {
                DriverStation.reportError("Failed to load Choreo trajectory '" + name + "'", ex.getStackTrace());
            }
        }
    }

    // ==================================================================
    // Auto path preview (shown on the Elastic field before enabling)
    // ==================================================================
    private static final String CHOREO_PREFIX = "Choreo: ";
    private String previewedAutoName = null;
    private boolean previewFlipped = false;
    private int previewRoutineRevision = -1;
    private List<Pose2d> previewPoses = List.of();

    /**
     * Poses of the currently-selected auto, for the Elastic field preview
     * ({@link Dashboard}). Reloads only when the selection or the alliance flip
     * changes; empty for the "None" option or an unparseable name.
     */
    public List<Pose2d> getAutoPreviewPoses() {
        String selected = autoChooser.get(); // AKit-logged selection: replay-safe
        boolean flip = AutoBuilder.shouldFlip();
        // The routine revision joins the cache key because a composed routine can
        // change while the SELECTION does not: somebody retypes a step and the
        // preview must follow, or the field is showing an auto the robot no longer
        // has. It is a counter rather than the text so this stays a cheap compare.
        int revision = autoComposer.routineRevision();
        if (!Objects.equals(selected, previewedAutoName) || flip != previewFlipped
                || revision != previewRoutineRevision) {
            previewedAutoName = selected;
            previewFlipped = flip;
            previewRoutineRevision = revision;
            previewPoses = new ArrayList<>();
            for (PathPlannerPath path : pathsForSelection(selected)) {
                previewPoses.addAll((flip ? path.flipPath() : path).getPathPoses());
            }
        }
        return previewPoses;
    }

    /**
     * The paths a chooser option will drive, for the preview and the start-pose
     * seed. The composed routine answers for itself (its paths were loaded and
     * checked during validation); everything else resolves from the deploy
     * directory exactly as it always did.
     */
    private List<PathPlannerPath> pathsForSelection(String optionName) {
        if (AutoComposer.OPTION_NAME.equals(optionName)) {
            return autoComposer.paths();
        }
        return loadAutoPaths(optionName);
    }

    /** Resolves an auto option name ("Choreo: X" or a PathPlanner auto) to its path
     *  group. Package-private so {@code AutoPreviewTest} can exercise it directly. */
    static List<PathPlannerPath> loadAutoPaths(String optionName) {
        if (optionName == null) {
            return List.of();
        }
        try {
            if (optionName.startsWith(CHOREO_PREFIX)) {
                return List.of(PathPlannerPath.fromChoreoTrajectory(optionName.substring(CHOREO_PREFIX.length())));
            }
            return PathPlannerAuto.getPathGroupFromAutoFile(optionName);
        } catch (Exception ex) {
            return List.of(); // "None" / unparseable -> nothing to preview or seed
        }
    }

    /** Called from Robot.disabledInit(): idle the state machine and stop outputs. */
    public void setDisabled() {
        superstructure.setState(SuperState.IDLE);
        superstructure.resetStateEntry(); // IDLE entry actions re-fire next loop (climber hold)
        momentaryWasHeld = false; // don't force HOLD on the first teleop loop after re-enable
        swerve.stop();
        elevator.stop();
        arm.stop();
        wrist.stop();
        turret.stop();
        shooter.stop();
        intake.stop();
        indexer.stop();
        endEffector.stop();
        climber.stop();
    }
}
