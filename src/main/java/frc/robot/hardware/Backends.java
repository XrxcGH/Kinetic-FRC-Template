package frc.robot.hardware;

import java.util.function.DoubleSupplier;

import frc.robot.Constants.LoggingConstants.Mode;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.hardware.HardwareSelection.MechanismInputs;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIONeo;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.climber.ClimberIONeo;
import frc.robot.subsystems.climber.ClimberIOTalonFX;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIONeo;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.endeffector.EndEffectorIO;
import frc.robot.subsystems.endeffector.EndEffectorIONeo;
import frc.robot.subsystems.endeffector.EndEffectorIOTalonFX;
import frc.robot.subsystems.indexer.IndexerIO;
import frc.robot.subsystems.indexer.IndexerIONeo;
import frc.robot.subsystems.indexer.IndexerIOTalonFX;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIONeo;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.GyroIOPigeon2;
import frc.robot.subsystems.swerve.ModuleIO;
import frc.robot.subsystems.swerve.ModuleIONeo;
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.ModuleIOTalonFX;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIONeo;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhoton;
import frc.robot.subsystems.wrist.WristIO;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.subsystems.wrist.WristIOTalonFX;

/**
 * The one place an IO class is chosen. Each method builds the IO that
 * {@link BackendChoice} picks for the shipped {@code Constants.Hardware}
 * selection and the given mode; RobotContainer passes the result straight to
 * the subsystem.
 *
 * <p>Swap hardware in {@code Constants.Hardware} (or a mechanism's
 * {@code MOTOR} line), not here. The boot check in {@code Robot} runs first, so
 * by the time a method here runs the selection is one this branch can build.
 */
public final class Backends {

    private Backends() {}

    private static HardwareSelection selection() {
        return Resolved.shipped().selection();
    }

    private static BackendChoice.MechanismIoKind mechanism(Mode mode, String name) {
        for (MechanismInputs m : selection().mechanisms()) {
            if (m.name().equals(name)) {
                return BackendChoice.mechanism(mode, m.motor(), m.motorField());
            }
        }
        throw new IllegalStateException("No mechanism named " + name + " in the hardware selection.");
    }

    private static IllegalStateException notBuilt(String what) {
        return new IllegalStateException(what + " is not built yet; the boot hardware check should have "
            + "refused it. See BackendChoice.notBuiltYet.");
    }

    // ------------------------------------------------------------------
    // Swerve
    // ------------------------------------------------------------------

    public static GyroIO gyro(Mode mode) {
        switch (BackendChoice.gyro(mode, selection())) {
            case PIGEON2:
                return new GyroIOPigeon2();
            case ADIS16470:
            case ADIS16448:
            case NAVX:
                throw notBuilt("GYRO = " + selection().gyro());
            default:
                // SIM, or GYRO = NONE: Swerve integrates its heading from the module states.
                return new GyroIO() {};
        }
    }

    /** The offset and inversions a real module runs with: typed, measured, or missing. */
    private static SwerveCalibration.Applied calibration(ModuleConfig cfg) {
        return SwerveCalibration.boot().module(SwerveCalibration.Corner.of(cfg));
    }

    public static ModuleIO module(Mode mode, ModuleConfig cfg) {
        switch (BackendChoice.module(mode, selection())) {
            case TALONFX:
                return new ModuleIOTalonFX(cfg, calibration(cfg));
            case SPARK:
                return new ModuleIONeo(cfg, calibration(cfg));
            case SIM:
                return new ModuleIOSim();
            default:
                return new ModuleIO() {};
        }
    }

    // ------------------------------------------------------------------
    // Mechanisms. Both vendor IOs carry their own physics (TalonFXSimState,
    // SparkSim), so SIM builds the same IO as REAL and "switch one constant
    // to NEO" is exercised by simulateJava and the tests.
    // ------------------------------------------------------------------

    public static ElevatorIO elevator(Mode mode) {
        switch (mechanism(mode, "Elevator")) {
            case TALONFX: return new ElevatorIOTalonFX();
            case SPARK: return new ElevatorIONeo();
            default: return new ElevatorIO() {};
        }
    }

    public static ArmIO arm(Mode mode) {
        switch (mechanism(mode, "Arm")) {
            case TALONFX: return new ArmIOTalonFX();
            case SPARK: return new ArmIONeo();
            default: return new ArmIO() {};
        }
    }

    public static WristIO wrist(Mode mode) {
        switch (mechanism(mode, "Wrist")) {
            case TALONFX: return new WristIOTalonFX();
            case SPARK: return new WristIONeo();
            default: return new WristIO() {};
        }
    }

    public static TurretIO turret(Mode mode) {
        switch (mechanism(mode, "Turret")) {
            case TALONFX: return new TurretIOTalonFX();
            case SPARK: return new TurretIONeo();
            default: return new TurretIO() {};
        }
    }

    public static ShooterIO shooter(Mode mode) {
        switch (mechanism(mode, "Shooter")) {
            case TALONFX: return new ShooterIOTalonFX();
            case SPARK: return new ShooterIONeo();
            default: return new ShooterIO() {};
        }
    }

    /** By PIVOT_MOTOR; validation holds ROLLER_MOTOR to the same controller family. */
    public static IntakeIO intake(Mode mode) {
        switch (mechanism(mode, "IntakePivot")) {
            case TALONFX: return new IntakeIOTalonFX();
            case SPARK: return new IntakeIONeo();
            default: return new IntakeIO() {};
        }
    }

    public static IndexerIO indexer(Mode mode) {
        switch (mechanism(mode, "Indexer")) {
            case TALONFX: return new IndexerIOTalonFX();
            case SPARK: return new IndexerIONeo();
            default: return new IndexerIO() {};
        }
    }

    public static EndEffectorIO endEffector(Mode mode) {
        switch (mechanism(mode, "EndEffector")) {
            case TALONFX: return new EndEffectorIOTalonFX();
            case SPARK: return new EndEffectorIONeo();
            default: return new EndEffectorIO() {};
        }
    }

    public static ClimberIO climber(Mode mode) {
        switch (mechanism(mode, "Climber")) {
            case TALONFX: return new ClimberIOTalonFX();
            case SPARK: return new ClimberIONeo();
            default: return new ClimberIO() {};
        }
    }

    // ------------------------------------------------------------------
    // Vision
    // ------------------------------------------------------------------

    /**
     * @param headingDegrees the robot heading for Limelight MegaTag2. While
     *        ENABLED the estimator's heading is exactly gyro plus offset (Vision
     *        refuses to fuse Limelight theta), so this supplier can never feed
     *        MegaTag2 its own output. While DISABLED, MegaTag1 corrects the
     *        heading and MegaTag2 is not consulted.
     */
    public static VisionIO vision(Mode mode, DoubleSupplier headingDegrees) {
        switch (BackendChoice.vision(mode, selection().vision())) {
            case LIMELIGHT:
                return new VisionIOLimelight(headingDegrees);
            case PHOTONVISION:
                return new VisionIOPhoton();
            default:
                return new VisionIO() {};
        }
    }
}
