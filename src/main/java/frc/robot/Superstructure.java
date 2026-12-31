package frc.robot;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.littletonrobotics.junction.AutoLogOutput;

import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.endeffector.EndEffector;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.util.AimingCalculator;
import frc.robot.util.AllianceFlipUtil;

/**
 * The STATE MACHINE that runs the whole robot. This project is state-based, not
 * command-based: the robot is always in exactly one {@link SuperState}, and
 * {@link #periodic()} drives every mechanism to the setpoints that state
 * requires. All coordination (arm+wrist poses, shoot-on-move) lives here.
 *
 * SENSORS: by design no sensor is wired in. Where a sensor would normally
 * auto-advance a state (e.g. INTAKE -> HOLD once a piece is captured), the
 * operator does it manually instead, and a comment shows exactly where to add
 * the sensor. See {@link Sensors} for the catalog + integration recipe.
 *
 * To command the robot, set the state ({@link #setState}). Teleop does this from
 * controller polling; autonomous does it from PathPlanner named commands.
 */
public class Superstructure {

    public enum SuperState {
        START,       // just enabled: everything stays where it is until the first button, operator stick, or auto action
        IDLE,        // everything stowed / stopped
        INTAKE,      // deploy + run rollers (operator presses HOLD when captured*)
        HOLD,        // piece secured, everything stowed
        EJECT,       // spit a piece back out
        AIM,         // spin up + aim (shoot-on-move) without firing
        SHOOT,       // aim, and feed once at speed + on target
        SCORE_LOW,   // elevator + arm + wrist to a low scoring pose
        SCORE_MID,
        SCORE_HIGH,
        CLIMB_DEPLOY,
        CLIMB,
        MANUAL,      // operator drives elevator + arm directly from sticks
        TEST         // Test mode: the state machine commands NOTHING (SysId owns actuators)
    }

    private final Swerve swerve;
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

    private final AimingCalculator aiming = new AimingCalculator(
        ShooterConstants.DISTANCE_TO_FLYWHEEL_RPS,
        ShooterConstants.DISTANCE_TO_LAUNCH_ANGLE_DEG,
        ShooterConstants.DISTANCE_TO_FLIGHT_TIME_SEC,
        ShooterConstants.LAUNCH_FORWARD_OFFSET_METERS,
        ShooterConstants.LAUNCH_LEFT_OFFSET_METERS,
        ShooterConstants.LAUNCH_HEIGHT_METERS,
        ShooterConstants.RELEASE_LATENCY_SEC);

    private SuperState state = SuperState.START;
    private SuperState prevState = null; // last state applied; null until the second loop
    private boolean inputsRead = false; // the mechanisms read their inputs after periodic()
    private double manualElevator = 0.0;
    private double manualArm = 0.0;

    private double prevFieldVx = 0.0;
    private double prevFieldVy = 0.0;
    // Timer.getTimestamp() (NOT getFPGATimestamp) follows AdvantageKit's
    // deterministic time source, so the acceleration estimate replays correctly.
    private double prevTime = Timer.getTimestamp();

    // Acceleration here is two wheel-derived velocity samples 20 ms apart
    // subtracted from each other, which is mostly measurement noise. Feeding that
    // raw into the aim makes the turret chase the noise. A single-pole low pass
    // costs three lines and removes most of the harm. See
    // ShooterConstants.ACCEL_FILTER_TIME_CONSTANT_SEC for when to change it.
    private final LinearFilter accelXFilter = LinearFilter.singlePoleIIR(
        ShooterConstants.ACCEL_FILTER_TIME_CONSTANT_SEC, Constants.LOOP_PERIOD_SECS);
    private final LinearFilter accelYFilter = LinearFilter.singlePoleIIR(
        ShooterConstants.ACCEL_FILTER_TIME_CONSTANT_SEC, Constants.LOOP_PERIOD_SECS);

    private AimingCalculator.ShotParameters lastShot =
        new AimingCalculator.ShotParameters(0, 0, 0, 0, false);

    /** @param mechanisms every mechanism, also the ones that are named one by one here */
    public Superstructure(Swerve swerve, List<Mechanism> mechanisms, Elevator elevator, Arm arm, Wrist wrist,
            Turret turret, Shooter shooter, Intake intake, Indexer indexer, EndEffector endEffector, Climber climber) {
        this.swerve = swerve;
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
    }

    public void setState(SuperState newState) { state = newState; }

    /** True while {@code state} is one of the SCORE_* states. */
    public boolean isScoreState() {
        return state == SuperState.SCORE_LOW || state == SuperState.SCORE_MID || state == SuperState.SCORE_HIGH;
    }

    /**
     * Operator-held release for the SCORE_* states (X button while scoring): the
     * end effector spits the piece while held, and only once the elevator, arm,
     * and wrist have actually reached the scoring pose. Without this, a piece could never
     * leave the robot from a score state.
     */
    public void setScoreRelease(boolean release) { scoreRelease = release; }
    private boolean scoreRelease = false;

    @AutoLogOutput(key = "Superstructure/State")
    public SuperState getState() { return state; }
    public boolean isAiming() { return state == SuperState.AIM || state == SuperState.SHOOT; }

    public void setManualInputs(double elevatorStick, double armStick) {
        manualElevator = elevatorStick;
        manualArm = armStick;
    }

    public AimingCalculator.ShotParameters getLastShot() { return lastShot; }

    @AutoLogOutput(key = "Superstructure/ShotDistance")
    public double getShotDistance() { return lastShot.distanceMeters(); }

    /** Runs the state machine. Call once per loop from RobotContainer. */
    public void periodic() {
        // *ADD A SENSOR HERE: to auto-advance INTAKE -> HOLD when a piece is
        //  captured, read a beam-break/CANrange (see Sensors.java) and do:
        //    if (state == SuperState.INTAKE && intake.hasPiece()) state = SuperState.HOLD;

        // In the first loop no mechanism has read where it stands. "Stay where you are" would
        // be 0 then, and it would go there if the robot is enabled already, for example after
        // the code restarted in a match. They start without power, so one loop later is soon enough.
        if (!inputsRead) {
            inputsRead = true;
            return;
        }

        // A stick or an auto action can ask for another state before START was ever applied.
        // What that state does not command must be held too, and not stay without power.
        if (prevState == null) {
            holdStill();
        }

        boolean onEntry = state != prevState;
        prevState = state;
        applyState(state, onEntry);
    }

    private void applyState(SuperState s, boolean onEntry) {
        // TEST: hands-off - SysId / characterization commands own the actuators. At the
        // start every mechanism stays where it is: a target left over from before must
        // not move it, and a raised one must not sink.
        if (s == SuperState.TEST) {
            if (onEntry) {
                holdStill();
            }
            return;
        }
        // START: somebody may have moved a mechanism by hand while the robot was
        // disabled, and must not get a finger caught when it is enabled. So the
        // targets follow the mechanisms until the robot is enabled, and stay there.
        if (s == SuperState.START) {
            if (onEntry || DriverStation.isDisabled()) {
                holdStill();
            }
            return;
        }

        // ---- SAFE DEFAULTS FIRST, for every actuator ----
        // Each case below overrides ONLY what it names, so a state can never
        // "forget" an actuator and leave it running at a previous state's command
        // (the bug class where AIM inherited INTAKE's spinning rollers).
        // Exclusions: the CLIMBER holds its last commanded target so a climb
        // survives state changes (only IDLE and the CLIMB states command it), and
        // MANUAL/EJECT own the elevator/arm/wrist position axes - applying the
        // stow default there would stomp MANUAL's capture-on-release latch (the
        // subsystem-side mode check would never see DUTY_CYCLE) and would slam a
        // raised mechanism to STOWED mid-eject.
        if (s != SuperState.MANUAL && s != SuperState.EJECT) {
            stowElevatorArmWrist();
        }
        idleShooterTurret();
        intake.retract();
        intake.setRollerSpeed(0);
        indexer.stop();
        endEffector.hold(); // light grip on any held piece

        switch (s) {
            case IDLE:
                endEffector.stop();
                // Capture the climber hold target ONCE on entry. Re-capturing every
                // loop would let the target follow any sag, so it could never hold
                // against a load.
                if (onEntry) {
                    climber.holdCurrentPosition();
                }
                break;

            case INTAKE:
                intake.deploy();
                intake.setRollerSpeed(IntakeConstants.ROLLER_INTAKE_SPEED);
                indexer.intake();
                endEffector.intake();
                break;

            case HOLD:
                // The defaults ARE the hold pose, except for one thing: keep the
                // flywheel turning. HOLD means a piece is aboard and a shot is
                // coming, and letting the wheel spin all the way down means the
                // first ball of the next volley waits for it to climb from zero.
                shooter.idle();
                break;

            case EJECT:
                // Eject from the CURRENT pose (captured once on entry) - forcing a
                // stow at full profile speed while simultaneously spitting the
                // piece out would throw it unpredictably.
                if (onEntry) {
                    holdElevatorArmWrist();
                }
                intake.deploy();
                intake.setRollerSpeed(IntakeConstants.ROLLER_EJECT_SPEED);
                indexer.eject();
                endEffector.score();
                break;

            case AIM:
                aim();
                break;

            case SHOOT:
                aim();
                if (canTakeTheShot()) {
                    indexer.feed();
                }
                break;

            case SCORE_LOW: score(ElevatorConstants.Preset.LOW); break;
            case SCORE_MID: score(ElevatorConstants.Preset.MID); break;
            case SCORE_HIGH: score(ElevatorConstants.Preset.HIGH); break;

            case CLIMB_DEPLOY: climber.extend(); break;
            case CLIMB: climber.climb(); break;

            case MANUAL:
                // The operator takes over, so a move to a scoring pose stops, also on
                // the axes whose stick is not touched.
                if (onEntry) {
                    holdElevatorArmWrist();
                }
                elevator.setManual(manualElevator);
                arm.setManual(manualArm);
                break;

            case TEST:
                break; // unreachable (early return above); here for switch completeness
        }
    }

    /**
     * The mechanisms that are not near their stowed position and that HOLD and IDLE would
     * stow. Not the climber: they leave it where it is, so the Dashboard has its own alert for it.
     */
    public List<String> notStowed() {
        List<String> names = new ArrayList<>();
        for (Mechanism mechanism : mechanisms) {
            if (!mechanism.isNearStowed()) {
                names.add(mechanism.getName().toLowerCase(Locale.ROOT));
            }
        }
        return names;
    }

    /** Every mechanism stays where it is now, held against gravity, and everything that spins stops. */
    private void holdStill() {
        mechanisms.forEach(Mechanism::holdStill);
    }

    /**
     * The gate that decides whether a ball may be fed. Four questions, and all
     * four have to be yes.
     *
     * The two "can we even make this shot" checks matter as much as the two
     * "have the mechanisms arrived" ones, because without them an impossible shot
     * looks like a perfect one. The turret trims an out-of-travel aim angle to
     * its limit and then reports being on target, against the trimmed number. The
     * lookup tables hand back their end row for any distance past the last one
     * you measured, with no complaint. In both cases the mechanism converges
     * beautifully on a command that misses. Holding the piece and driving
     * somewhere the shot exists is always the better play.
     *
     * All four are logged separately ({@code Shooter/AtSpeed},
     * {@code Turret/AtTarget}, {@code Turret/TargetClamped},
     * {@code Superstructure/ShotInTableRange}), because when the robot stops
     * shooting on the field the only question that matters is WHICH one is false,
     * and one combined boolean cannot answer it.
     */
    private boolean canTakeTheShot() {
        return shooter.isAtSpeed()
            && turret.isAtTarget()
            && !turret.isTargetClamped()
            && lastShot.withinTableRange();
    }

    /** Logged so a "why won't it shoot" question is answerable from a match log. */
    @AutoLogOutput(key = "Superstructure/ShotInTableRange")
    public boolean isShotInTableRange() { return lastShot.withinTableRange(); }

    private void holdElevatorArmWrist() {
        elevator.holdCurrentPosition();
        arm.holdCurrentAngle();
        wrist.holdCurrentAngle();
    }

    private void stowElevatorArmWrist() {
        elevator.setGoal(ElevatorConstants.Preset.STOWED);
        arm.setGoal(ArmConstants.Preset.STOWED);
        wrist.setGoal(WristConstants.Preset.STOWED);
    }

    private void idleShooterTurret() {
        shooter.stop();
        turret.setAngle(0);
    }

    private void score(ElevatorConstants.Preset height) {
        // Everything else (shooter, turret, intake, indexer, EE hold) comes from
        // the applyState defaults - this only names what scoring changes.
        elevator.setGoal(height);
        arm.setGoal(ArmConstants.Preset.SCORE);
        wrist.setGoal(WristConstants.Preset.SCORE);
        // Release gate: the operator holds X (see RobotContainer) AND the
        // mechanisms have arrived - otherwise the default hold keeps the piece.
        if (scoreRelease && elevator.isAtTarget() && arm.isAtTarget() && wrist.isAtTarget()) {
            endEffector.score();
        }
    }

    /**
     * Shoot-on-the-move: solve for the turret angle, flywheel speed, and launch
     * angle that hit {@link ShooterConstants#TARGET_POSITION} while moving, then
     * command the turret + flywheels. (The launch angle is solved too - wire it
     * to a hood if you have one.)
     */
    private void aim() {
        Pose2d pose = swerve.getPose();
        ChassisSpeeds fieldSpeeds =
            ChassisSpeeds.fromRobotRelativeSpeeds(swerve.getRobotRelativeSpeeds(), pose.getRotation());

        double now = Timer.getTimestamp();
        double dt = now - prevTime;
        Translation2d fieldAccel = new Translation2d();
        if (dt > 1e-4) {
            fieldAccel = new Translation2d(
                accelXFilter.calculate((fieldSpeeds.vxMetersPerSecond - prevFieldVx) / dt),
                accelYFilter.calculate((fieldSpeeds.vyMetersPerSecond - prevFieldVy) / dt));
        }
        prevFieldVx = fieldSpeeds.vxMetersPerSecond;
        prevFieldVy = fieldSpeeds.vyMetersPerSecond;
        prevTime = now;

        // TARGET_POSITION is defined for the BLUE alliance; flip it on red.
        lastShot = aiming.solve(pose, fieldSpeeds, fieldAccel,
            AllianceFlipUtil.apply(ShooterConstants.TARGET_POSITION));
        turret.setAngleWithChassisFF(lastShot.turretAngleDeg(), fieldSpeeds.omegaRadiansPerSecond);
        shooter.setSpeed(lastShot.flywheelRps());
    }
}
