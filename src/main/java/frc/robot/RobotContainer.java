package frc.robot;

import java.io.File;
import java.io.FileNotFoundException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.function.Function;
import java.util.function.Supplier;

import com.fasterxml.jackson.databind.ObjectMapper;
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
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.Hardware;
import frc.robot.Superstructure.SuperState;
import frc.robot.auto.AutoAction;
import frc.robot.auto.AutoComposer;
import frc.robot.auto.AutoGuard;
import frc.robot.auto.PathJoins;
import frc.robot.hardware.Backends;
import frc.robot.hardware.Resolved;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.TuningManifest;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.endeffector.EndEffector;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.leds.LEDs;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.wrist.Wrist;

/**
 * Owns every subsystem, the {@link Superstructure} state machine, and the
 * controller polling that drives it.
 *
 * STATE-BASED (no Trigger bindings) + ADVANTAGEKIT IO. Each subsystem is built
 * with the IO {@link Backends} picks from {@code Constants.Hardware} and
 * {@link LoggingConstants#getMode()}:
 *   - REAL: the hardware IO ({@code XxxIOTalonFX} for a TalonFX motor or
 *     {@code XxxIONeo} for a SPARK MAX motor - selected per mechanism by its
 *     {@code MOTOR} line, and for the swerve modules by {@link Hardware#DRIVE_MOTOR}).
 *   - SIM: the hardware IO (mechanisms advance physics inside it) / {@code ModuleIOSim}.
 *   - REPLAY: a no-op IO, so inputs come from the log.
 *
 * ================================ CONTROLS =================================
 * DRIVER (0): left/right stick drive+rotate (alliance-aware field-centric);
 *   A hold = X-lock brake; Left bumper = zero heading; (test) hold Back/Start + X/Y = SysId.
 * OPERATOR (1): A/B/Start = INTAKE/HOLD/IDLE; Y/X/Back (hold) = AIM/SHOOT/EJECT;
 *   D-pad down/left/up = SCORE_LOW/MID/HIGH; RB/LB = climber DEPLOY/CLIMB;
 *   left/right stick Y = MANUAL elevator/arm; (test) hold Back/Start + X/Y = elevator SysId.
 * WHEN TELEOP STARTS, a button pressed earlier does nothing, and a button that is
 *   still held does nothing until it is let go and pressed again. The sticks and
 *   the driver's A (X-lock, which only stops the robot) work at once.
 * OPERATOR X releases the piece in a SCORE state and shoots otherwise. A light
 *   touch of an operator stick starts MANUAL, where X does nothing: press the
 *   D-pad again to release, or B before you shoot. A D-pad, A, B, Start, bumper,
 *   or stick used while X shoots ends that press of X.
 * ===========================================================================
 */
public class RobotContainer {
    private final double MaxSpeed = Resolved.Swerve.maxLinearSpeedMps();
    private final double MaxAngularRate = Resolved.Swerve.maxAngularSpeedRadPerSec();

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
    /** Every mechanism, in the order of their periodic(). {@link #add} fills it. */
    private final List<Mechanism> mechanisms = new ArrayList<>();
    private final Superstructure superstructure;
    private final LEDs leds;
    private final Dashboard dashboard;

    // Chooser of auto NAMES, not Commands: the selected name is logged (and
    // replayed) by AdvantageKit, and the command is built FRESH on every enable -
    // WPILib forbids re-composing or re-scheduling a composed Command instance.
    final LoggedDashboardChooser<String> autoChooser; // package-private for the tests

    // The runtime-composable autonomous routine (see frc.robot.auto.AutoComposer).
    // It is an ADDITION to the chooser above, never a replacement: it contributes
    // exactly one more option, and only once somebody has actually composed
    // something, so a team that ignores it sees the chooser they saw before.
    final AutoComposer autoComposer = new AutoComposer();
    private boolean composedOptionOffered = false;

    private boolean momentaryWasHeld = false;

    // True from the start of teleop until the operator has let go of every
    // hold-to-run button and the D-pad (see forgetButtonPresses).
    private boolean operatorMustRelease = true;
    // A press of X stays what it began as until the operator lets go: a release in a SCORE_* state, or a SHOOT.
    // A newer choice ends a SHOOT press early, and the rest of that press does nothing.
    private boolean xWasHeld = false;
    private boolean xIsRelease = false;
    private boolean xIsSpent = false;
    private int lastDpad = -1; // the last scoring direction since the D-pad was let go
    private boolean dpadIsSpent = false;
    private boolean driverWasConnected = false;
    private boolean operatorWasConnected = false;

    private final HeldSysId driveSysId = new HeldSysId();
    private final HeldSysId elevatorSysId = new HeldSysId();

    public RobotContainer() {
        this(null);
    }

    /** @param testVisionIO cameras for a test to control, or null for the ones in Constants.Hardware */
    RobotContainer(VisionIO testVisionIO) {
        // Every IO comes from Backends, which picks it from Constants.Hardware (and
        // each mechanism's MOTOR line) for this mode: the hardware IO on REAL, the
        // same IO or the physics sim on SIM, a no-op on REPLAY.
        Mode mode = LoggingConstants.getMode();

        // ---- Drivetrain (AKit-native: gyro + 4 module IOs) ----
        swerve = new Swerve(Backends.gyro(mode),
            Backends.module(mode, SwerveConstants.FRONT_LEFT),
            Backends.module(mode, SwerveConstants.FRONT_RIGHT),
            Backends.module(mode, SwerveConstants.BACK_LEFT),
            Backends.module(mode, SwerveConstants.BACK_RIGHT));

        // ---- Mechanisms ---- (always through add(), see there)
        elevator = add(new Elevator(Backends.elevator(mode)));
        arm = add(new Arm(Backends.arm(mode)));
        wrist = add(new Wrist(Backends.wrist(mode)));
        turret = add(new Turret(Backends.turret(mode)));
        shooter = add(new Shooter(Backends.shooter(mode)));
        intake = add(new Intake(Backends.intake(mode)));
        indexer = add(new Indexer(Backends.indexer(mode)));
        endEffector = add(new EndEffector(Backends.endEffector(mode)));
        climber = add(new Climber(Backends.climber(mode)));

        // ---- Vision (Hardware.VISION) ----
        VisionIO visionIO = testVisionIO != null ? testVisionIO
            : Backends.vision(mode, () -> swerve.getRotation().getDegrees());
        vision = new Vision(swerve, visionIO);

        superstructure = new Superstructure(
            swerve, mechanisms, elevator, arm, wrist, turret, shooter, intake, indexer, endEffector, climber);

        // ADD a sensor for "has game piece" (see Sensors.java) and replace this
        // placeholder so the LEDs turn green when a piece is held.
        leds = new LEDs(() -> false, superstructure::isAiming);

        registerNamedCommands();
        autoChooser = new LoggedDashboardChooser<>("Auto Mode");
        autoChooser.addDefaultOption("None", "None");
        AutoBuilder.getAllAutoNames().stream().sorted()
            .forEach(name -> autoChooser.addOption(name, name));
        addChoreoAutos();

        dashboard = new Dashboard(swerve, vision, superstructure, mechanisms, elevator, arm, wrist, turret,
            shooter, intake, indexer, endEffector, climber, leds, autoComposer,
            this::getAutoPreviewPoses, this::getAutoStartProblem, this::getLastLoopMillis);
    }

    /**
     * Puts a mechanism in the one list that everything asks which every mechanism needs: its
     * periodic(), the stop when the robot is disabled, "enabling moves nothing", the alerts, and
     * Driver/Ready. MechanismListTest fails when one was built without it.
     */
    private <M extends Mechanism> M add(M mechanism) {
        mechanisms.add(mechanism);
        return mechanism;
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

        mechanisms.forEach(Mechanism::periodic);

        swerve.periodic();
        vision.periodic();
        leds.update();
        dashboard.update();
    }

    private double lastLoopMillis = 0.0;

    /** Called by Robot with the time of the whole loop, ms (without writing the log). */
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
        // WPILib cannot clear the presses of a controller that is unplugged, so
        // clear them when it comes back.
        if (driver.isConnected() && !driverWasConnected) {
            forgetPresses(driver);
        }
        if (operator.isConnected() && !operatorWasConnected) {
            forgetPresses(operator);
            operatorMustRelease = true; // or an X that was held all along counts as a new press
        }
        driverWasConnected = driver.isConnected();
        operatorWasConnected = operator.isConnected();

        driveChassis();
        selectSuperstructureState();
    }

    /**
     * Forgets every button press so far, on both controllers. WPILib remembers a
     * press until somebody reads it, so without this a button tapped while the
     * robot is disabled would act on the first loop of teleop. Robot calls it when
     * teleop starts, when Test starts, and when autonomous ends.
     *
     * <p>A button that is still HELD at that moment does nothing either: the
     * operator has to let go and press again. The sticks are not included, so a
     * driver can hold the stick through the change from autonomous to teleop.
     */
    public void forgetButtonPresses() {
        forgetPresses(driver);
        forgetPresses(operator);
        momentaryWasHeld = false;
        operatorMustRelease = true;
        superstructure.setScoreRelease(false);
        driveSysId.requireRelease();
        elevatorSysId.requireRelease();
    }

    /** Reads (and so clears) the "was pressed" and "was released" memory of every button. */
    private static void forgetPresses(XboxController controller) {
        for (int button = 1; button <= controller.getButtonCount(); button++) {
            controller.getRawButtonPressed(button);
            controller.getRawButtonReleased(button);
        }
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
        double omegaIn = -MathUtil.applyDeadband(driver.getRightX(), OperatorConstants.ROTATION_DEADBAND);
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
        // The hold-to-run buttons and the D-pad are read as "is it down now", so
        // one that was already down when teleop started has to be let go first.
        boolean yHeld = operator.getYButton();
        boolean xHeld = operator.getXButton();
        boolean backHeld = operator.getBackButton();
        int dpad = operator.getPOV();
        if (operatorMustRelease) {
            operatorMustRelease = yHeld || xHeld || backHeld || dpad != -1;
            yHeld = false;
            xHeld = false;
            backHeld = false;
            dpad = -1;
        }

        boolean aPressed = operator.getAButtonPressed();
        boolean bPressed = operator.getBButtonPressed();
        boolean startPressed = operator.getStartButtonPressed();
        boolean rbPressed = operator.getRightBumperButtonPressed();
        boolean lbPressed = operator.getLeftBumperButtonPressed();
        double elevatorStick = -deadband(operator.getLeftY());
        double armStick = -deadband(operator.getRightY());
        boolean dpadScores = dpad == 0 || dpad == 180 || dpad == 270;
        boolean newDpad = dpadScores && dpad != lastDpad;
        boolean otherChoice = aPressed || bPressed || startPressed || rbPressed || lbPressed
            || elevatorStick != 0 || armStick != 0;
        boolean newChoice = newDpad || otherChoice;
        if (dpadScores || dpad == -1) {
            lastDpad = dpad; // a thumb that slips between two directions and back is no new press
        }
        // A button or a stick ends a D-pad that is still held, or nobody could call off a scoring move.
        if (newDpad) {
            dpadIsSpent = false;
        }
        if (otherChoice) {
            dpadIsSpent = true;
        }
        dpadScores = dpadScores && !dpadIsSpent;

        // X while in a SCORE_* state is the RELEASE control (spit the piece once
        // the mechanisms have arrived), NOT momentary SHOOT. The start of the press
        // decides: an X that is still held after scoring must not begin a shot, and
        // one that began as SHOOT must not spit the piece out at a scoring height.
        // A D-pad that is down in the same loop counts first. In MANUAL, which one
        // touch of a stick starts, X does nothing: a SHOOT would bring the elevator down.
        if (xHeld && !xWasHeld) {
            xIsRelease = dpadScores || superstructure.isScoreState();
            xIsSpent = !xIsRelease && superstructure.getState() == SuperState.MANUAL;
        }
        if (xHeld && !xIsRelease && newChoice) {
            xIsSpent = true; // the newest press wins, and its state stays
        }
        xWasHeld = xHeld;
        superstructure.setScoreRelease(xHeld && xIsRelease && superstructure.isScoreState());

        // Momentary AIM/SHOOT/EJECT (hold-to-run). Processed BEFORE the discrete
        // state buttons so a discrete press in the same loop as a momentary
        // release wins instead of being overwritten by the fall-back to HOLD.
        boolean shootHeld = xHeld && !xIsRelease && !xIsSpent;
        boolean momentaryHeld = yHeld || shootHeld || backHeld;
        if (yHeld) {
            superstructure.setState(SuperState.AIM);
        } else if (shootHeld) {
            superstructure.setState(SuperState.SHOOT);
        } else if (backHeld) {
            superstructure.setState(SuperState.EJECT);
        } else if (momentaryWasHeld) {
            superstructure.setState(SuperState.HOLD);
        }
        momentaryWasHeld = momentaryHeld;

        if (aPressed) superstructure.setState(SuperState.INTAKE);
        if (bPressed) superstructure.setState(SuperState.HOLD);
        if (startPressed) superstructure.setState(SuperState.IDLE);
        if (rbPressed) superstructure.setState(SuperState.CLIMB_DEPLOY);
        if (lbPressed) superstructure.setState(SuperState.CLIMB);
        switch (dpadScores ? dpad : -1) {
            case 180: superstructure.setState(SuperState.SCORE_LOW); break;
            case 270: superstructure.setState(SuperState.SCORE_MID); break;
            case 0:   superstructure.setState(SuperState.SCORE_HIGH); break;
            default: break;
        }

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
    // HOLD-TO-RUN. DRIVER Back/Start + Y/X = drive SysId; OPERATOR Back/Start +
    // Y/X = elevator SysId (the mechanism characterization exemplar). Letting go
    // of either button stops the test, and so does disabling.
    // ==================================================================
    /**
     * Called from Robot.testInit. Every mechanism stays where it is. From here on
     * the state machine commands nothing, and only SysId moves the elevator.
     */
    public void setTestMode() {
        superstructure.setState(SuperState.TEST);
    }

    /** Called from Robot.testExit: ends any SysId test that is still running. */
    public void stopSysId() {
        driveSysId.stop();
        elevatorSysId.stop();
    }

    /** Which SysId test the held buttons ask for. */
    private enum SysIdTest { NONE, DYNAMIC_FORWARD, DYNAMIC_REVERSE, QUASISTATIC_FORWARD, QUASISTATIC_REVERSE }

    /** Back or Start picks the test, and Y or X the direction. Anything else is NONE. */
    private static SysIdTest heldTest(XboxController controller) {
        boolean dynamic = controller.getBackButton();
        boolean quasistatic = controller.getStartButton();
        boolean forward = controller.getYButton();
        boolean reverse = controller.getXButton();
        if (dynamic == quasistatic || forward == reverse) {
            return SysIdTest.NONE; // nothing held, or two buttons that contradict each other
        }
        if (dynamic) {
            return forward ? SysIdTest.DYNAMIC_FORWARD : SysIdTest.DYNAMIC_REVERSE;
        }
        return forward ? SysIdTest.QUASISTATIC_FORWARD : SysIdTest.QUASISTATIC_REVERSE;
    }

    /** Runs one mechanism's SysId test for exactly as long as its buttons are held. */
    private static final class HeldSysId {
        private SysIdTest held = SysIdTest.NONE;
        private Command running = null;
        private boolean mustRelease = true;

        void update(SysIdTest now, Function<SysIdTest, Command> build) {
            if (mustRelease) {
                mustRelease = now != SysIdTest.NONE;
                return;
            }
            if (now == held) {
                // Still held, or still released. A test that reached its time or
                // distance limit does not start again until the buttons are let go.
                return;
            }
            if (held != SysIdTest.NONE) {
                // Let go, or straight to another test. That one must be let go and
                // pressed again, so the motors never jump from +4 V to -4 V.
                requireRelease();
                return;
            }
            held = now;
            running = build.apply(now);
            CommandScheduler.getInstance().schedule(running);
        }

        void stop() {
            if (running != null) {
                running.cancel(); // its end() sends 0 volts
            }
            running = null;
            held = SysIdTest.NONE;
        }

        void requireRelease() {
            stop();
            mustRelease = true;
        }
    }

    public void runTestMode() {
        driveSysId.update(heldTest(driver), test -> {
            switch (test) {
                case DYNAMIC_FORWARD: return swerve.sysIdDynamic(Direction.kForward);
                case DYNAMIC_REVERSE: return swerve.sysIdDynamic(Direction.kReverse);
                case QUASISTATIC_FORWARD: return swerve.sysIdQuasistatic(Direction.kForward);
                default: return swerve.sysIdQuasistatic(Direction.kReverse);
            }
        });
        elevatorSysId.update(heldTest(operator), test -> {
            switch (test) {
                case DYNAMIC_FORWARD: return elevator.sysIdDynamic(Direction.kForward);
                case DYNAMIC_REVERSE: return elevator.sysIdDynamic(Direction.kReverse);
                case QUASISTATIC_FORWARD: return elevator.sysIdQuasistatic(Direction.kForward);
                default: return elevator.sysIdQuasistatic(Direction.kReverse);
            }
        });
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
        registerAction("ScoreHigh", "Move the elevator, arm, and wrist to the high scoring pose. It does not release "
                + "the piece.",
            () -> setStateCommand(SuperState.SCORE_HIGH));
        registerAction("Idle", "Stop everything and stow. Nothing is held.",
            () -> setStateCommand(SuperState.IDLE));

        // Actions that take a NUMBER, which is the part a .auto file's named
        // commands cannot express and the reason the composer has its own catalog.
        // Every bound below is enforced by the robot in AutoAction.build, so a
        // routine asking to wait 900 seconds waits the maximum instead.
        autoComposer.register(AutoAction
            .named("Wait", "Sit still and do nothing before the next step.")
            .param("seconds", "seconds", 0.0, AutoConstants.AUTO_SECONDS, 1.0,
                "How long to wait. The longest wait is the whole autonomous "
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
        // If the tags have been showing the same other place, believe them now.
        vision.snapIfDisputed();
        // Seed the starting pose ONLY when vision has NOT localized us recently. With
        // a fresh tag fix we keep the (accurate) vision pose and let the path
        // controller course-correct to the absolute final pose - so a slightly-off
        // placement still finishes on target. Without vision, fall back to the path's
        // nominal start pose. (The autos themselves no longer reset odometry:
        // "resetOdom": false in every .auto.)
        seedAutoStartPoseIfNeeded(selected);
        // The path controller drives straight to the path, whatever is in the way, so
        // a robot that is meters from the start would cross the field.
        // Standing still is safer.
        previewedAutoName = null; // read the files again: PathPlanner's hot reload can have changed them
        String problem = getAutoStartProblem();
        if (!problem.isEmpty()) {
            DriverStation.reportError("[Auto] " + problem, false);
            return Commands.none();
        }
        return guardAuto(buildAutoCommand(selected));
    }

    /** Ends the routine, and not the robot program, on an error or when the cameras dispute the pose. */
    Command guardAuto(Command routine) {
        boolean drives = routine.hasRequirement(swerve);
        // The actions only SET a state (SHOOT, INTAKE), so a routine that is cut short
        // would leave the rollers and the flywheel running. IDLE is what disabling does
        // too: nothing spins, and the elevator and the arm move down under control to
        // their stowed height; they do not drop. HOLD would keep the flywheel turning.
        return new AutoGuard(routine, () -> drives && vision.isPoseWrong()
            ? "The cameras keep seeing the robot somewhere else than the pose it drives by. "
                + CHECK_CAMERA_MOUNTING : "",
            () -> superstructure.setState(SuperState.IDLE));
    }

    private static final String CHECK_CAMERA_MOUNTING =
        "If the robot is where it should be, a camera's mounting numbers in VisionConstants are wrong.";

    /**
     * Why the selected auto will not run from here, or "" when it will. The tags
     * must put the robot within {@link AutoConstants#MAX_START_ERROR_METERS} of
     * the start of the first path. Without a tag fix there is nothing to compare,
     * and the robot starts from the path's own start pose. The Dashboard shows
     * this while the robot is still disabled, so there is time to fix it.
     *
     * <p>PathPlanner autos, Choreo trajectories, and the composed routine all count,
     * on both alliances. An auto whose files cannot be read, or whose paths do not
     * join (see {@link PathJoins}), is a problem too.
     */
    String getAutoStartProblem() {
        List<Pose2d> path = getAutoPreviewPoses();
        if (!previewProblem.isEmpty()) {
            return previewProblem;
        }
        if (path.isEmpty() || !vision.hasRecentFix()) {
            return "";
        }
        double meters = swerve.getPose().getTranslation().getDistance(path.get(0).getTranslation());
        if (meters <= AutoConstants.MAX_START_ERROR_METERS) {
            return "";
        }
        return String.format(java.util.Locale.ROOT, "Autonomous will not drive: the tags put the robot %.1f m "
            + "from the start of '%s'. Move the robot, or select the auto and the alliance that start here. %s",
            meters, previewedAutoName, CHECK_CAMERA_MOUNTING);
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
            return buildFromFiles(name);
        } catch (Exception ex) {
            DriverStation.reportError("Failed to build auto '" + name + "'", ex.getStackTrace());
            return Commands.none();
        }
    }

    private static Command buildFromFiles(String name) throws Exception {
        return name.startsWith(CHOREO_PREFIX)
            ? AutoBuilder.followPath(PathPlannerPath.fromChoreoTrajectory(name.substring(CHOREO_PREFIX.length())))
            : new PathPlannerAuto(name);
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
    private String previewProblem = ""; // why the selected auto cannot be used, or ""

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
            // The composed routine reports its own problems (see Dashboard).
            previewProblem = AutoComposer.OPTION_NAME.equals(selected) ? "" : autoFileProblem(selected);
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
            return readAutoPaths(optionName);
        } catch (Exception ex) {
            return List.of(); // "None" / unparseable -> nothing to preview or seed
        }
    }

    private static List<PathPlannerPath> readAutoPaths(String optionName) throws Exception {
        List<PathPlannerPath> paths = optionName.startsWith(CHOREO_PREFIX)
            ? Arrays.asList(PathPlannerPath.fromChoreoTrajectory(optionName.substring(CHOREO_PREFIX.length())))
            : PathPlannerAuto.getPathGroupFromAutoFile(optionName);
        if (paths.contains(null)) { // what PathPlanner gives for a split that Choreo no longer has
            throw new FileNotFoundException("a Choreo split that it uses is not in the .traj file");
        }
        return paths;
    }

    /** Why this auto cannot be used, or "": its files cannot be read, its paths do not join or take no time,
     *  it resets the odometry, or it cannot be built. Such an auto does not run, and must not look fine.
     *  Building it runs nothing. */
    static String autoFileProblem(String optionName) {
        if (optionName == null || optionName.equals("None")) {
            return "";
        }
        List<PathPlannerPath> paths;
        try {
            paths = readAutoPaths(optionName);
            String json = optionName.startsWith(CHOREO_PREFIX) ? "" : Files.readString(
                Filesystem.getDeployDirectory().toPath().resolve("pathplanner/autos/" + optionName + ".auto"));
            // PathPlanner turns this on in a new auto. It replaces the pose, heading included, with the
            // start of the path, so a robot that was placed turned drives off in another direction.
            if (!json.isEmpty() && new ObjectMapper().readTree(json).path("resetOdom").asBoolean()) {
                return "Autonomous will not drive: '" + optionName + "' has Reset Odometry on. "
                    + "Untick it in PathPlanner, save, and deploy again.";
            }
            String gap = json.isEmpty() ? "" : PathJoins.problemInAuto(json);
            if (!gap.isEmpty()) {
                return "Autonomous will not drive: in '" + optionName + "', " + gap;
            }
            for (PathPlannerPath path : paths) {
                String skipped = PathJoins.noTime(path);
                if (!skipped.isEmpty()) {
                    return "Autonomous will not drive: in '" + optionName + "', " + skipped;
                }
            }
        } catch (Exception ex) {
            return "Autonomous will not drive: the files of '" + optionName + "' cannot be read (" + ex
                + "). Open it in PathPlanner or Choreo, save it, and deploy again.";
        }
        try {
            // PathPlanner reports some errors only in the console, and gives an auto that does nothing.
            return !paths.isEmpty() && buildFromFiles(optionName).getRequirements().isEmpty()
                ? "Autonomous will not drive: PathPlanner cannot build '" + optionName + "'. The console says why." : "";
        } catch (Exception ex) {
            return "Autonomous will not drive: '" + optionName + "' cannot be built (" + ex.getMessage()
                + "). A command that requires the swerve cannot run during a path.";
        }
    }

    // What the tests look at.
    SuperState superstructureState() { return superstructure.getState(); }
    void setStateForTest(SuperState state) { superstructure.setState(state); }
    double shooterTargetRps() { return shooter.getTargetTopRps(); }
    double indexerSpeed() { return indexer.getCommandedSpeed(); }
    boolean elevatorTestRuns() {
        return CommandScheduler.getInstance().requiring(elevator) != null;
    }
    Vision visionForTest() { return vision; }
    List<Mechanism> mechanismsForTest() { return mechanisms; }

    /** Called from Robot.disabledInit(): stop every output, and move nothing at the next enable. */
    public void setDisabled() {
        superstructure.setState(SuperState.START);
        momentaryWasHeld = false; // don't force HOLD on the first teleop loop after re-enable
        superstructure.setScoreRelease(false); // or a later auto with a SCORE_* state lets go of the piece
        swerve.stop();
        mechanisms.forEach(Mechanism::stop);
    }
}
