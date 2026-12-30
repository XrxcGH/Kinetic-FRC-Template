package frc.robot;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.util.PathPlannerLogging;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.cscore.HttpCamera.HttpCameraKind;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;

import frc.robot.Constants.LoggingConstants.Mode;
import frc.robot.Constants.Hardware;
import frc.robot.Constants.LoggingConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.auto.AutoComposer;
import frc.robot.hardware.Gyro;
import frc.robot.hardware.VisionBackend;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.ConfigProblems;
import frc.robot.util.TuningManifest;
import frc.robot.util.TuningSwitch;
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
import frc.robot.subsystems.wrist.Wrist;

/**
 * Central dashboard manager - the ONE place that publishes NetworkTables data
 * for Elastic and Glass, plus a couple of extra AdvantageScope outputs (the
 * detailed per-subsystem values are already logged by each subsystem's IO).
 *
 * Subsystems expose plain getters and know nothing about the dashboard;
 * {@link #update()} polls them once per loop from Robot.robotPeriodic().
 */
public class Dashboard {
    private final Swerve swerve;
    private final Vision vision;
    private final Superstructure superstructure;
    private final List<Mechanism> mechanisms;
    private final Elevator elevator;
    private final Arm arm;
    private final Wrist wrist;
    private final Turret turret;
    private final Shooter shooter;
    private final Intake intake;
    private final Indexer indexer;
    private final EndEffector endEffector;
    private final Climber climber;
    private final LEDs leds;
    private final AutoComposer autoComposer;

    private final Field2d field = new Field2d();
    private final NetworkTable swerveWidgetTable;
    private final NetworkTableEntry[] swerveWidgetAngleEntries = new NetworkTableEntry[4];
    private final NetworkTableEntry[] swerveWidgetVelocityEntries = new NetworkTableEntry[4];
    private NetworkTableEntry swerveWidgetRobotAngleEntry;
    // Kinetic stores each file in its own field frame, so the robot names the
    // frame its poses are in (VisionConstants.FIELD_FRAME). Set once; kept
    // as a field so the topic stays published for the life of the robot.
    private final StringPublisher fieldFramePublisher = NetworkTableInstance.getDefault()
        .getStringTopic(VisionConstants.FIELD_FRAME_TOPIC).publish();

    // "Draggables": one log folder that gathers every field-space pose worth
    // dragging into AdvantageScope's 3D (or 2D) field view. Everything here is
    // autologged via @AutoLogOutput, so it all shows up under a single, easy-to-
    // find "Draggables" table you can multi-select and drop onto the field.
    @AutoLogOutput(key = "Draggables/RobotPose")
    private Pose2d robotPose = new Pose2d();
    @AutoLogOutput(key = "Draggables/RobotPose3d")
    private Pose3d robotPose3d = new Pose3d();
    @AutoLogOutput(key = "Draggables/AimTarget")
    private Pose3d aimTarget = new Pose3d();
    // The selected auto's path (shown while disabled), the path PathPlanner is
    // actively following (autos AND obstacle-aware pathfinding), and its target.
    @AutoLogOutput(key = "Draggables/AutoPreview")
    private Pose2d[] autoPreview = new Pose2d[0];
    @AutoLogOutput(key = "Draggables/ActivePath")
    private Pose2d[] activePath = new Pose2d[0];
    // Array (0 or 1 poses) so "no target" logs as empty instead of a stale pose.
    @AutoLogOutput(key = "Draggables/TargetPose")
    private Pose2d[] targetPose = new Pose2d[0];

    /** Poses of the currently-selected auto (from RobotContainer), for the preview. */
    private final Supplier<List<Pose2d>> autoPreviewSupplier;
    /** Last preview list published; the supplier caches, so a same-reference
     *  result means nothing changed and the NT republish can be skipped. */
    private List<Pose2d> lastPublishedPreview = null;

    // LOGGED Mechanism2d (AdvantageKit) - reaches the log/replay AND NT, and
    // avoids the SmartDashboard-era class WPILib deletes in 2027.
    @AutoLogOutput(key = "Draggables/Mechanism2d")
    private final LoggedMechanism2d mechanism = new LoggedMechanism2d(1.5, 2.5);
    private final LoggedMechanismLigament2d elevatorLigament;
    private final LoggedMechanismLigament2d armLigament;

    // Articulated 3D component poses (robot-relative) for the AdvantageScope robot
    // model; ZeroedComponents is the all-at-rest reference used to line the model up.
    @AutoLogOutput(key = "Draggables/Components")
    private final Pose3d[] componentPoses = new Pose3d[LoggingConstants.NUM_COMPONENTS];
    @AutoLogOutput(key = "Draggables/ZeroedComponents")
    private final Pose3d[] zeroedComponentPoses = new Pose3d[LoggingConstants.NUM_COMPONENTS];

    private final Alert lowBatteryAlert = new Alert(
        "Battery resting voltage is low - swap the battery before the next match.", AlertType.kWarning);
    private final Alert elevatorSyncAlert = new Alert(
        "Elevator sides out of sync. If they get farther apart, the elevator stops. Check for a slipped belt, binding, "
            + "or a motor controller that lost power for a moment. After lost power, disable, hold the carriage, and lower it. "
            + "Then turn the whole robot off and on.", AlertType.kWarning);
    private static final String SIDES_APART = "The elevator is switched off, because its two sides were too far apart. Check "
        + "the belt, then disable and enable the robot. If it stops again, disable, hold the carriage, "
        + "and lower it. Then turn the whole robot off and on.";
    private static final String FOLLOWER_FORGOT = "The elevator is switched off, because its second motor lost power for a "
        + "moment and forgot its height. Disable, hold the carriage, and lower it. Then turn the whole robot off and on. "
        + "Disabling and enabling alone does not help.";
    private final Alert elevatorStoppedAlert = new Alert(SIDES_APART, AlertType.kError);
    // ---- Competition-day health alerts: computed state finally SURFACED ----
    private final Alert mechanismDisconnectedAlert = new Alert("", AlertType.kError);
    private final Alert gyroDisconnectedAlert = new Alert(
        "Swerve gyro disconnected - heading falls back to wheel-delta integration.", AlertType.kError);
    private final Alert modulesDisconnectedAlert = new Alert("", AlertType.kError);
    private final Alert steerLostAlert = new Alert("", AlertType.kError);
    // A module with no encoder offset or inversion (typed or measured) refuses
    // to drive; this names it and the routine that measures it.
    private final Alert swerveUncalibratedAlert = new Alert("", AlertType.kError);
    // A measured steer inversion the module preset disagrees with, a drive
    // pattern that suggests a wheel was pointed wrong, or a file not written.
    private final Alert swerveCalibrationCheckAlert = new Alert("", AlertType.kWarning);
    private final Alert cameraDisconnectedAlert = new Alert("", AlertType.kWarning);
    private final Alert allianceUnknownAlert = new Alert(
        "Alliance UNKNOWN - alliance-relative driving and field flipping assume BLUE.", AlertType.kError);
    private final Alert driverJoystickAlert = new Alert(
        "Driver controller (port 0) is not connected.", AlertType.kError);
    private final Alert operatorJoystickAlert = new Alert(
        "Operator controller (port 1) is not connected.", AlertType.kError);
    private final Alert brownoutAlert = new Alert(
        "Robot browned out this power cycle - check the battery and wiring before the next match.", AlertType.kWarning);
    private final Alert canErrorAlert = new Alert(
        "CAN bus utilization is critically high (>90% sustained).", AlertType.kWarning);
    private final Alert loopOverrunAlert = new Alert(
        "Robot loop is overrunning its 20 ms budget (sustained).", AlertType.kWarning);
    private final Alert dirtyBuildAlert = new Alert(
        "Deployed code was built from a DIRTY git tree - this log cannot be traced to a commit.", AlertType.kWarning);
    // The one thing a drive team must never discover during a match: this robot
    // is not running the numbers in its own source code. The text is rewritten
    // each loop because the count is the useful half of it. It is a WARNING and
    // not an ERROR because tuning is a thing teams do on purpose, and an error
    // that fires during normal work is an error people learn to ignore.
    private final Alert tuningAlert = new Alert("", AlertType.kWarning);
    // ---- The composed autonomous routine (frc.robot.auto.AutoComposer) ----
    // Built from AutoComposer.ROOT rather than typed out, so an alert can never
    // point somebody at a topic that was renamed on the other side.
    private static final String REPORT_KEY = AutoComposer.ROOT + "/_Composed/Report";
    // Three separate alerts because they are three different conversations, and
    // folding them into one would mean the loudest of them sets the tone for all
    // three. The text of each is rewritten every loop because the useful half is
    // the detail (which problem, how many steps).
    //
    // ERROR: the routine is selected and will not run. This is the failure this
    // whole feature exists to prevent, caught while the robot is still disabled.
    private final Alert composedInvalidAlert = new Alert("", AlertType.kError);
    // INFO: the routine is selected and WILL run. Not a fault, but the drive team
    // must know that autonomous is about to do something that is not in any file a
    // programmer can open on a laptop.
    private final Alert composedSelectedAlert = new Alert("", AlertType.kInfo);
    // WARNING: a routine exists but has problems, or cannot be saved. Both are pit
    // work rather than field work, and both are silent disasters if nobody says so.
    private final Alert composedProblemAlert = new Alert("", AlertType.kWarning);
    // The selected auto will refuse to run from where the tags put the robot.
    private final Alert autoStartAlert = new Alert("", AlertType.kError);
    /** A mechanism is not stowed. Only a warning: the auto still runs. */
    private final Alert notStowedAlert = new Alert("", AlertType.kWarning);
    private final Alert climberOutAlert = new Alert(
        "The climber is still out. With nothing on its hook and nobody near it, enable the robot and press CLIMB (the "
            + "operator's left bumper). Or turn the robot off, and wind it in by hand.", AlertType.kWarning);
    private boolean brownoutLatched = false;
    private final Debouncer canDebouncer = new Debouncer(1.0);
    private final Debouncer loopDebouncer = new Debouncer(1.0);
    private final Supplier<String> autoStartProblemSupplier;
    private final DoubleSupplier loopMillisSupplier;
    // CAN status is an expensive native call - poll at ~4 Hz, not 50 Hz.
    private int canPollCounter = 0;
    private double cachedCanUtilization = 0.0;

    public Dashboard(Swerve swerve, Vision vision, Superstructure superstructure, List<Mechanism> mechanisms,
            Elevator elevator, Arm arm,
            Wrist wrist, Turret turret, Shooter shooter, Intake intake, Indexer indexer, EndEffector endEffector,
            Climber climber, LEDs leds, AutoComposer autoComposer,
            Supplier<List<Pose2d>> autoPreviewSupplier, Supplier<String> autoStartProblemSupplier,
            DoubleSupplier loopMillisSupplier) {
        this.swerve = swerve;
        this.autoComposer = autoComposer;
        this.autoPreviewSupplier = autoPreviewSupplier;
        this.autoStartProblemSupplier = autoStartProblemSupplier;
        this.loopMillisSupplier = loopMillisSupplier;
        this.vision = vision;
        this.superstructure = superstructure;
        this.mechanisms = mechanisms;
        this.elevator = elevator;
        this.arm = arm;
        this.wrist = wrist;
        this.turret = turret;
        this.shooter = shooter;
        this.intake = intake;
        this.indexer = indexer;
        this.endEffector = endEffector;
        this.climber = climber;
        this.leds = leds;

        for (int i = 0; i < componentPoses.length; i++) {
            componentPoses[i] = new Pose3d();
            zeroedComponentPoses[i] = new Pose3d();
        }

        elevatorLigament = mechanism.getRoot("Superstructure", 0.75, 0.05)
            .append(new LoggedMechanismLigament2d("Elevator", LoggingConstants.ARM_PIVOT_HEIGHT_METERS, 90, 8,
                new Color8Bit(Color.kOrange)));
        armLigament = elevatorLigament
            .append(new LoggedMechanismLigament2d("Arm", LoggingConstants.ARM_LENGTH_METERS, -180, 6,
                new Color8Bit(Color.kCyan)));

        SmartDashboard.putData("Field", field);
        // The layout's Command Scheduler widget reads this (shows running commands).
        SmartDashboard.putData("Command Scheduler",
            edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance());

        // PathPlanner pushes the path it is CURRENTLY following (both autos and the
        // obstacle-aware pathfinder used by AutoAlign) and its target pose here.
        // Draw both on the Elastic field and log them under Draggables. While
        // DISABLED, clear instead of draw: the only "paths" that run disabled are
        // PathPlanner's boot-time warmup commands (which would paint a phantom
        // path), and a path canceled by disabling should clear, not linger.
        PathPlannerLogging.setLogActivePathCallback(poses -> {
            List<Pose2d> safe = (poses == null || DriverStation.isDisabled()) ? List.of() : poses;
            activePath = safe.toArray(new Pose2d[0]);
            field.getObject("Active Path").setPoses(safe);
            if (safe.isEmpty()) {
                // PathPlanner never clears the target pose itself - clear it with the path.
                targetPose = new Pose2d[0];
                field.getObject("Target Pose").setPoses(List.of());
            }
        });
        PathPlannerLogging.setLogTargetPoseCallback(pose -> {
            if (!DriverStation.isDisabled()) {
                targetPose = new Pose2d[] {pose};
                field.getObject("Target Pose").setPose(pose);
            }
        });

        swerveWidgetTable = NetworkTableInstance.getDefault()
            .getTable("SmartDashboard").getSubTable("Swerve Drive");
        swerveWidgetTable.getEntry(".type").setString("SwerveDrive");
        // Cache the widget entries once - no per-loop string building / lookups.
        String[] labels = {"Front Left", "Front Right", "Back Left", "Back Right"};
        for (int i = 0; i < 4; i++) {
            swerveWidgetAngleEntries[i] = swerveWidgetTable.getEntry(labels[i] + " Angle");
            swerveWidgetVelocityEntries[i] = swerveWidgetTable.getEntry(labels[i] + " Velocity");
        }
        swerveWidgetRobotAngleEntry = swerveWidgetTable.getEntry("Robot Angle");

        fieldFramePublisher.set(VisionConstants.FIELD_FRAME);

        if (Hardware.VISION == VisionBackend.LIMELIGHT) {
            for (String name : VisionConstants.LIMELIGHT_NAMES) {
                CameraServer.addCamera(new HttpCamera(
                    "limelight-" + name,
                    "http://limelight-" + name + ".local:5800/stream.mjpg",
                    HttpCameraKind.kMJPGStreamer));
            }
        }
    }

    public void update() {
        publishDrivetrain();
        publishSuperstructureVisualization();
        publishDraggables();
        publishAutoPreview();
        publishMechanismTelemetry();
        publishVitals();
        publishAlerts();
    }

    /**
     * Draws the selected auto's path on the Elastic field so the drive team can see
     * it BEFORE enabling. Shown only while disabled - once the robot is enabled the
     * "Active Path" object (the path actually being run) takes over.
     */
    private void publishAutoPreview() {
        List<Pose2d> poses = DriverStation.isDisabled() ? autoPreviewSupplier.get() : List.of();
        if (poses == lastPublishedPreview) {
            return; // unchanged (supplier caches; List.of() is a singleton) - skip the churn
        }
        lastPublishedPreview = poses;
        autoPreview = poses.toArray(new Pose2d[0]);
        field.getObject("Auto Preview").setPoses(poses);
    }

    private void publishDrivetrain() {
        robotPose = swerve.getPose();
        ChassisSpeeds speeds = swerve.getRobotRelativeSpeeds();
        SwerveModuleState[] states = swerve.getModuleStates();
        field.setRobotPose(robotPose);
        SmartDashboard.putNumber("Swerve/Speed",
            Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
        SmartDashboard.putNumber("Swerve/Heading", robotPose.getRotation().getDegrees());
        if (states != null && states.length == 4) {
            for (int i = 0; i < 4; i++) {
                swerveWidgetAngleEntries[i].setDouble(states[i].angle.getRadians());
                swerveWidgetVelocityEntries[i].setDouble(states[i].speedMetersPerSecond);
            }
            swerveWidgetRobotAngleEntry.setDouble(robotPose.getRotation().getRadians());
        }
    }

    private void publishSuperstructureVisualization() {
        double heightMeters = Units.inchesToMeters(elevator.getPositionInches());
        double armAngleDeg = arm.getAngleDegrees();
        double wristAngleDeg = wrist.getAngleDegrees();

        elevatorLigament.setLength(LoggingConstants.ARM_PIVOT_HEIGHT_METERS + heightMeters);
        armLigament.setAngle(armAngleDeg - 180.0);

        // Robot frame: X forward, Y left, Z up. VERIFY offsets/signs against CAD.
        componentPoses[LoggingConstants.ELEVATOR_CARRIAGE_INDEX] = new Pose3d(0, 0, heightMeters, Rotation3d.kZero);
        componentPoses[LoggingConstants.ARM_INDEX] = new Pose3d(
            0, 0, LoggingConstants.ARM_PIVOT_HEIGHT_METERS + heightMeters,
            new Rotation3d(0, -Units.degreesToRadians(armAngleDeg), 0));
        componentPoses[LoggingConstants.WRIST_INDEX] = new Pose3d(
            0, 0, LoggingConstants.ARM_PIVOT_HEIGHT_METERS + heightMeters,
            new Rotation3d(0, -Units.degreesToRadians(armAngleDeg + wristAngleDeg), 0));
    }

    /**
     * Refreshes the derived {@code Draggables/} poses. {@link #robotPose} and
     * {@link #componentPoses} are already updated above; this lifts the robot pose
     * into 3D and places the (alliance-flipped) aiming target so all of them can be
     * dragged straight into AdvantageScope's 3D field.
     */
    private void publishDraggables() {
        robotPose3d = new Pose3d(robotPose);
        aimTarget = new Pose3d(
            AllianceFlipUtil.apply(ShooterConstants.TARGET_POSITION), Rotation3d.kZero);
    }

    private void publishMechanismTelemetry() {
        SmartDashboard.putString("Superstructure/State", superstructure.getState().name());

        SmartDashboard.putNumber("Elevator/Height", elevator.getPositionInches());
        SmartDashboard.putBoolean("Elevator/At Target", elevator.isAtTarget());
        SmartDashboard.putNumber("Arm/Angle", arm.getAngleDegrees());
        SmartDashboard.putBoolean("Arm/At Target", arm.isAtTarget());
        SmartDashboard.putNumber("Wrist/Angle", wrist.getAngleDegrees());
        SmartDashboard.putNumber("Turret/Angle", turret.getAngleDegrees());

        SmartDashboard.putNumber("Shooter/Top RPS", shooter.getTopRps());
        SmartDashboard.putNumber("Shooter/Bottom RPS", shooter.getBottomRps());
        SmartDashboard.putBoolean("Shooter/At Speed", shooter.isAtSpeed());
        var shot = superstructure.getLastShot();
        SmartDashboard.putNumber("Shooter/Solve Distance", shot.distanceMeters());
        SmartDashboard.putNumber("Shooter/Solve Turret Deg", shot.turretAngleDeg());
        SmartDashboard.putNumber("Shooter/Solve Flywheel RPS", shot.flywheelRps());
        // The two reasons a shot is refused even though everything looks ready.
        // "In Range" false means the distance is past the last row of the lookup
        // tables, so the numbers above are a guess. See Superstructure.
        SmartDashboard.putBoolean("Shooter/Solve In Range", shot.withinTableRange());
        SmartDashboard.putBoolean("Turret/Aim Clamped", turret.isTargetClamped());

        SmartDashboard.putNumber("Intake/Pivot Angle", intake.getPivotAngleDegrees());
        SmartDashboard.putBoolean("Intake/Deployed", intake.isDeployed());
        // Surfaced for the pit: a bad intake cycle is either a jam the robot
        // cleared by itself or something mechanical, and these tell them apart.
        SmartDashboard.putBoolean("Intake/Jammed", intake.isJammed());
        SmartDashboard.putBoolean("Intake/Unjamming", intake.isUnjamming());
        SmartDashboard.putNumber("Indexer/Speed", indexer.getCommandedSpeed());
        SmartDashboard.putNumber("EndEffector/Speed", endEffector.getCommandedSpeed());
        SmartDashboard.putNumber("Climber/Position", climber.getPositionRotations());

        SmartDashboard.putString("Vision/Backend", vision.getBackendName());
        SmartDashboard.putBoolean("Vision/Has Target", vision.hasTarget());
        SmartDashboard.putNumber("Vision/Accepted Measurements", vision.getAcceptedMeasurements());

        SmartDashboard.putString("LEDs/State", leds.getState() != null ? leds.getState().name() : "INIT");
    }

    private void publishVitals() {
        SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());
        SmartDashboard.putNumber("Battery Voltage", RobotController.getBatteryVoltage());
        // getCANStatus is an expensive native call - refresh at ~4 Hz.
        if (++canPollCounter >= 12) {
            canPollCounter = 0;
            cachedCanUtilization = RobotController.getCANStatus().percentBusUtilization;
        }
        // Published as a PERCENTAGE (0-100) to match the layout's bar scale;
        // getCANStatus reports a 0-1 fraction.
        SmartDashboard.putNumber("CAN Utilization", cachedCanUtilization * 100.0);
        SmartDashboard.putNumber("Loop Time ms", loopMillisSupplier.getAsDouble());

        // Live tuning, at a glance, next to the battery and the loop time: is it
        // on right now, and how many values are not what the deployed code says.
        // Two plain topics rather than one string so a team can drop a boolean
        // light and a number on their own Elastic layout without parsing anything.
        SmartDashboard.putBoolean("Tuning/Live", TuningSwitch.isEnabled());
        SmartDashboard.putNumber("Tuning/Overrides", TuningManifest.getOverrideCount());

        // The composed autonomous routine, as three plain topics a team can drop
        // onto their own Elastic layout without parsing anything: is one selected,
        // will it run, and how many steps is it. The full text lives at
        // /Auto/_Composed/Report for anybody who wants to read the steps.
        SmartDashboard.putBoolean("Auto/Composed Selected", autoComposer.isSelected());
        SmartDashboard.putBoolean("Auto/Composed Valid", autoComposer.isValid());
        SmartDashboard.putNumber("Auto/Composed Steps", autoComposer.stepCount());
    }

    /**
     * Surfaces the composed autonomous routine, which is the one piece of robot
     * behavior that does not live in a file anybody can open on a laptop.
     *
     * <p>All three alerts are silent on a robot with nothing composed, which is
     * every robot that ignores the feature. The validation itself happens in
     * {@link AutoComposer}, every loop, while the robot is disabled; this is only
     * the part that puts it in front of a person.
     */
    private void publishComposedAutoAlerts() {
        boolean selected = autoComposer.isSelected();
        boolean valid = autoComposer.isValid();
        boolean exists = autoComposer.hasRoutine();

        if (selected && !valid) {
            composedInvalidAlert.setText("Autonomous is set to the composed routine and it WILL "
                + "NOT RUN: " + autoComposer.whyNotValid()
                + " Fix it, or pick a different auto. See " + REPORT_KEY + ".");
        }
        composedInvalidAlert.set(selected && !valid);

        if (selected && valid) {
            composedSelectedAlert.setText("Autonomous will run the COMPOSED routine ("
                + autoComposer.stepCount() + " steps), not a .auto file. The steps are listed at "
                + REPORT_KEY + ".");
        }
        composedSelectedAlert.set(selected && valid);

        // Two pit-work problems, in priority order: a routine that will not run is
        // worse than one that will not survive a power cycle, but both are things
        // to find out now rather than at the field.
        //
        // whyNotValid() rather than firstProblem() because a routine of nothing but
        // comments has no steps and no problems, and "until it is fixed:" followed
        // by nothing is not a sentence anybody can act on.
        String note = "";
        if (exists && !valid && !selected) {
            note = "The composed auto routine will not run as written: "
                + autoComposer.whyNotValid()
                + " It is not selected, so this is pit work rather than a fault.";
        } else if (!autoComposer.saveNote().isEmpty()) {
            // Deliberately NOT gated on a routine existing: the loudest case here is
            // a robot that came up unable to read the routine file, which means
            // there is no routine precisely because something went wrong.
            note = autoComposer.saveNote();
        }
        if (!note.isEmpty()) {
            composedProblemAlert.setText(note);
        }
        composedProblemAlert.set(!note.isEmpty());
    }

    private void publishAlerts() {
        lowBatteryAlert.set(DriverStation.isDisabled() && RobotController.getBatteryVoltage() < 12.0);
        elevatorSyncAlert.set(!elevator.sidesInSync() && !elevator.isStoppedForSides());
        elevatorStoppedAlert.setText(elevator.followerForgotItsHeight() ? FOLLOWER_FORGOT : SIDES_APART);
        elevatorStoppedAlert.set(elevator.isStoppedForSides());

        // Mechanism disconnects: one alert naming every offender.
        List<String> disconnected = new ArrayList<>();
        boolean zeroLost = false;
        for (Mechanism mechanism : mechanisms) {
            if (!mechanism.isConnected()) {
                disconnected.add(mechanism.getName());
            }
            zeroLost |= mechanism.isZeroLost(); // its own alert says so
        }
        if (!disconnected.isEmpty()) {
            mechanismDisconnectedAlert.setText("Motor(s) not responding on CAN: " + String.join(", ", disconnected));
        }
        mechanismDisconnectedAlert.set(!disconnected.isEmpty());

        gyroDisconnectedAlert.set(gyroMissing(Hardware.GYRO, SIMULATED, swerve.isGyroConnected()));
        List<String> silentModules = swerve.silentModules();
        if (!silentModules.isEmpty()) {
            modulesDisconnectedAlert.setText("Swerve module(s) not responding on CAN: " + String.join(", ", silentModules));
        }
        modulesDisconnectedAlert.set(!silentModules.isEmpty());
        List<String> lostModules = swerve.modulesWithoutSteerAngle();
        if (!lostModules.isEmpty()) {
            steerLostAlert.setText("Swerve module(s) without power, because the steer motor restarted and does not know "
                + "its angle: " + String.join(", ", lostModules) + ". The robot drives on the other wheels. If this "
                + "stays, check the CANcoder and the steer motor's power wires, and turn the robot off and on.");
        }
        steerLostAlert.set(!lostModules.isEmpty());
        String refusal = swerve.getCalibrationRefusal();
        if (!refusal.isEmpty()) {
            swerveUncalibratedAlert.setText(refusal);
        }
        swerveUncalibratedAlert.set(!refusal.isEmpty());
        String calibrationWarning = swerve.getCalibrationWarning();
        if (!calibrationWarning.isEmpty()) {
            swerveCalibrationCheckAlert.setText(calibrationWarning);
        }
        swerveCalibrationCheckAlert.set(!calibrationWarning.isEmpty());

        List<String> silentCameras = new ArrayList<>();
        for (int i = 0; i < vision.getCameraCount(); i++) {
            if (!vision.isCameraConnected(i)) {
                silentCameras.add(vision.getCameraName(i));
            }
        }
        if (!silentCameras.isEmpty()) {
            cameraDisconnectedAlert.setText("Camera(s) not connected: " + String.join(", ", silentCameras));
        }
        cameraDisconnectedAlert.set(!silentCameras.isEmpty());

        boolean dsAttached = DriverStation.isDSAttached();
        allianceUnknownAlert.set(dsAttached && !AllianceFlipUtil.isAllianceKnown());
        driverJoystickAlert.set(dsAttached && !DriverStation.isJoystickConnected(0));
        operatorJoystickAlert.set(dsAttached && !DriverStation.isJoystickConnected(1));

        // Brownouts latch for the whole power cycle - a transient dip that
        // cleared itself is still a battery/wiring conversation in the pit.
        brownoutLatched |= RobotController.isBrownedOut();
        brownoutAlert.set(brownoutLatched);

        // Tuning: live, overridden, or both. Deliberately NOT folded into
        // Driver/Ready below - Ready means "the hardware is answering and the
        // robot can be staged", and a team that is mid-tuning-session would see it
        // stuck false and learn to ignore the one light that has to keep meaning
        // something. This alert is the separate, louder channel for it.
        boolean tuningLive = TuningSwitch.isEnabled();
        int overrides = TuningManifest.getOverrideCount();
        if (tuningLive || overrides > 0) {
            tuningAlert.setText(tuningLive
                ? (overrides > 0
                    ? "LIVE TUNING IS ON and " + overrides + " value(s) differ from the deployed "
                        + "code. Read /Tuning/_Snapshot before the next match."
                    : "LIVE TUNING IS ON. Nothing has been changed yet, but a dashboard edit "
                        + "will now reach a mechanism. It turns itself off on an FMS.")
                : "Live tuning is OFF, but " + overrides + " value(s) STILL differ from the "
                    + "deployed code. They stay until the robot is rebooted; /Tuning/_Snapshot "
                    + "lists them.");
        }
        tuningAlert.set(tuningLive || overrides > 0);

        publishComposedAutoAlerts();
        // Only while disabled, when there is still time to move the robot.
        String startProblem = DriverStation.isDisabled() ? autoStartProblemSupplier.get() : "";
        if (!startProblem.isEmpty()) {
            autoStartAlert.setText(startProblem);
        }
        autoStartAlert.set(!startProblem.isEmpty());

        // Enabling moves nothing, so an auto drives with every mechanism where it is now.
        List<String> notStowed = DriverStation.isDisabled() ? superstructure.notStowed() : List.of();
        if (!notStowed.isEmpty()) {
            notStowedAlert.setText("Not stowed: " + String.join(", ", notStowed) + ". Autonomous will drive like "
                + "this, and a raised robot can tip. Lower it, or start the auto with a stow action (Hold or Idle).");
        }
        notStowedAlert.set(!notStowed.isEmpty());
        climberOutAlert.set(DriverStation.isDisabled() && !climber.isRetracted());

        canErrorAlert.set(canDebouncer.calculate(cachedCanUtilization > 0.90));
        loopOverrunAlert.set(loopDebouncer.calculate(loopMillisSupplier.getAsDouble() > 20.0));
        dirtyBuildAlert.set("true".equals(BuildConstants.GIT_DIRTY));

        // One boolean the drive team can stage the robot on: all hardware
        // answering, every swerve module calibrated, alliance known, controllers
        // plugged in. Vision readiness is
        // separate so a tag-less pit doesn't mask a hardware problem.
        boolean ready = disconnected.isEmpty()
            && !zeroLost
            && !elevator.isStoppedForSides()
            && !ConfigProblems.any()
            && !gyroMissing(Hardware.GYRO, SIMULATED, swerve.isGyroConnected())
            && swerve.areModulesConnected()
            && !swerve.isDriveRefused()
            && lostModules.isEmpty()
            && dsAttached
            && AllianceFlipUtil.isAllianceKnown()
            && DriverStation.isJoystickConnected(0)
            && DriverStation.isJoystickConnected(1)
            && !brownoutLatched;
        SmartDashboard.putBoolean("Driver/Ready", ready);
        SmartDashboard.putBoolean("Driver/VisionReady", vision.hasRecentFix());
    }

    /**
     * True when a gyro is fitted and not answering. {@code GYRO = NONE} is a
     * choice (the heading comes from the wheels, and the boot check warns about
     * it), not a fault, so it raises no gyro alert and does not hold
     * Driver/Ready false for the whole match. The simulation has no gyro either.
     */
    static boolean gyroMissing(Gyro fitted, boolean simulated, boolean connected) {
        return fitted != Gyro.NONE && !simulated && !connected;
    }

    private static final boolean SIMULATED = LoggingConstants.getMode() == Mode.SIM;
}
