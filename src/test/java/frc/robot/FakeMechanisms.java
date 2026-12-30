package frc.robot;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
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
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TravelLimits;

/**
 * Every mechanism, with made-up motors that a test moves by hand, and the Superstructure
 * that commands them.
 *
 * <p>The tests ask for the lists of {@link #parts} and {@link #mechanisms}, so this is the one
 * place that names all mechanisms. When you remove a mechanism, take it out of here. When you
 * add one, add it to mechanisms, and when it counts a position, add a Part for it too: the
 * tests then check it like the others. MechanismListTest names one that is missing.
 */
final class FakeMechanisms {

    /** One mechanism that counts a position, in its own units. */
    static final class Part {
        final String name;
        final double min;
        final double max;
        final double stowed;
        /** True when HOLD and IDLE stow it. */
        final boolean stowedByIdle;

        double at; // where it stands, and what its motor says
        double speed; // what its motor says about its speed, per second
        boolean restarted;
        boolean secondRestarted; // its second motor, when it has one
        boolean silent; // its motor does not answer, and its last numbers stay
        String told = ""; // what its motor was told last: "position" or "neutral"
        final List<String> settings = new ArrayList<>(); // what its motor was sent

        Runnable periodic;
        DoubleConsumer goTo;
        DoubleSupplier target;
        BooleanSupplier zeroLost;

        Part(String name, double min, double max, double stowed, boolean stowedByIdle) {
            this.name = name;
            this.min = min;
            this.max = max;
            this.stowed = stowed;
            this.stowedByIdle = stowedByIdle;
            at = stowed;
        }

        double travel() { return max - min; }

        /** This part of its travel away from the stowed position, on the side with more room. */
        double away(double part) {
            return stowed + (max - stowed >= stowed - min ? part : -part) * travel();
        }

        void set(double min, double max) { settings.add("soft limits"); }
        void limits(double supply, double stator) { settings.add("current limits"); }
    }

    final List<Part> parts = new ArrayList<>();
    final List<Mechanism> mechanisms;
    final Swerve swerve =
        new Swerve(new GyroIO() {}, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
    final Elevator elevator;
    final Arm arm;
    final Wrist wrist;
    final Turret turret;
    final Shooter shooter;
    final Indexer indexer = new Indexer(new IndexerIO() {});
    final EndEffector endEffector = new EndEffector(new EndEffectorIO() {});
    final Superstructure superstructure;

    FakeMechanisms() { this(null, new ShooterIO() {}); }

    /** With a turret motor and flywheels of the test's own. */
    FakeMechanisms(TurretIO turretIO, ShooterIO shooterIO) {
        elevator = elevator();
        arm = arm();
        wrist = wrist();
        turret = turretIO == null ? turret() : new Turret(turretIO);
        shooter = new Shooter(shooterIO);
        Intake intake = intake();
        Climber climber = climber();
        mechanisms = List.of(elevator, arm, wrist, turret, shooter, intake, indexer, endEffector, climber);
        superstructure = new Superstructure(swerve, mechanisms, elevator, arm, wrist, turret, shooter, intake, indexer,
            endEffector, climber);
    }

    /** Gives the turret this travel, whatever the team typed, so that a test can aim to both sides. */
    static void setTravel(Turret turret, double min, double max) throws ReflectiveOperationException {
        var travel = Turret.class.getDeclaredField("travel");
        travel.setAccessible(true);
        travel.set(turret, new TravelLimits("Test turret", new LoggedTunableNumber("TestTurret/MinAngle", min),
            new LoggedTunableNumber("TestTurret/MaxAngle", max)));
    }

    Part part(String name) {
        return parts.stream().filter(p -> p.name.equals(name)).findFirst().orElseThrow();
    }

    private Part add(Part part) {
        parts.add(part);
        return part;
    }

    private Elevator elevator() {
        Part p = add(new Part("elevator", ElevatorConstants.MIN_POSITION, ElevatorConstants.MAX_POSITION,
            ElevatorConstants.Preset.STOWED.inches(), true));
        Elevator it = new Elevator(new ElevatorIO() {
            @Override
            public void updateInputs(ElevatorIOInputs in) {
                in.leaderConnected = !p.silent;
                in.followerConnected = true;
                in.leaderRestarted = p.restarted;
                in.followerRestarted = p.secondRestarted;
                in.positionInches = in.followerPositionInches = p.at;
                in.velocityInchesPerSec = p.speed;
            }

            @Override public void setPosition(double inches) { p.told = "position"; }
            @Override public void setNeutral() { p.told = "neutral"; }
            @Override public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) { p.settings.add("gains"); }
            @Override public void setMotionProfile(double velocity, double acceleration) { p.settings.add("profile"); }
            @Override public void setProfileTolerance(double inches) { p.settings.add("tolerance"); }
            @Override public void setCurrentLimits(double supply, double stator) { p.limits(supply, stator); }
            @Override public void setSoftLimits(double min, double max) { p.set(min, max); }
        });
        p.periodic = it::periodic;
        p.goTo = it::setPosition;
        p.target = it::getTargetInches;
        p.zeroLost = it::isZeroLost;
        return it;
    }

    private Arm arm() {
        Part p = add(new Part("arm", ArmConstants.MIN_ANGLE, ArmConstants.MAX_ANGLE,
            ArmConstants.Preset.STOWED.degrees(), true));
        Arm it = new Arm(new ArmIO() {
            @Override
            public void updateInputs(ArmIOInputs in) {
                in.connected = !p.silent;
                in.restarted = p.restarted;
                in.positionDeg = p.at;
                in.velocityDegPerSec = p.speed;
            }

            @Override public void setAngle(double degrees) { p.told = "position"; }
            @Override public void setNeutral() { p.told = "neutral"; }
            @Override public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) { p.settings.add("gains"); }
            @Override public void setMotionProfile(double velocity, double acceleration) { p.settings.add("profile"); }
            @Override public void setProfileTolerance(double degrees) { p.settings.add("tolerance"); }
            @Override public void setCurrentLimits(double supply, double stator) { p.limits(supply, stator); }
            @Override public void setSoftLimits(double min, double max) { p.set(min, max); }
        });
        p.periodic = it::periodic;
        p.goTo = it::setAngle;
        p.target = it::getTargetDegrees;
        p.zeroLost = it::isZeroLost;
        return it;
    }

    private Wrist wrist() {
        Part p = add(new Part("wrist", WristConstants.MIN_ANGLE, WristConstants.MAX_ANGLE,
            WristConstants.Preset.STOWED.degrees(), true));
        Wrist it = new Wrist(new WristIO() {
            @Override
            public void updateInputs(WristIOInputs in) {
                in.connected = !p.silent;
                in.restarted = p.restarted;
                in.positionDeg = p.at;
                in.velocityDegPerSec = p.speed;
            }

            @Override public void setAngle(double degrees) { p.told = "position"; }
            @Override public void setNeutral() { p.told = "neutral"; }
            @Override public void setGains(double kP, double kI, double kD, double kS, double kV, double kG) { p.settings.add("gains"); }
            @Override public void setMotionProfile(double velocity, double acceleration) { p.settings.add("profile"); }
            @Override public void setProfileTolerance(double degrees) { p.settings.add("tolerance"); }
            @Override public void setCurrentLimits(double supply, double stator) { p.limits(supply, stator); }
            @Override public void setSoftLimits(double min, double max) { p.set(min, max); }
        });
        p.periodic = it::periodic;
        p.goTo = it::setAngle;
        p.target = it::getTargetDegrees;
        p.zeroLost = it::isZeroLost;
        return it;
    }

    private Turret turret() {
        Part p = add(new Part("turret", TurretConstants.MIN_ANGLE, TurretConstants.MAX_ANGLE, 0.0, true));
        Turret it = new Turret(new TurretIO() {
            @Override
            public void updateInputs(TurretIOInputs in) {
                in.connected = true;
                in.restarted = p.restarted;
                in.positionDeg = p.at;
                in.velocityDegPerSec = p.speed;
            }

            @Override public void setAngle(double degrees, double velocityRps) { p.told = "position"; }
            @Override public void setNeutral() { p.told = "neutral"; }
            @Override public void setGains(double kP, double kI, double kD, double kS, double kV) { p.settings.add("gains"); }
            @Override public void setCurrentLimits(double supply, double stator) { p.limits(supply, stator); }
            @Override public void setSoftLimits(double min, double max) { p.set(min, max); }
        });
        p.periodic = it::periodic;
        p.goTo = it::setAngle;
        p.target = it::getTargetDegrees;
        p.zeroLost = it::isZeroLost;
        return it;
    }

    private Intake intake() {
        Part p = add(new Part("intake", IntakeConstants.PIVOT_MIN_ANGLE, IntakeConstants.PIVOT_MAX_ANGLE,
            IntakeConstants.PIVOT_RETRACTED, true));
        Intake it = new Intake(new IntakeIO() {
            @Override
            public void updateInputs(IntakeIOInputs in) {
                in.pivotConnected = in.rollerConnected = true;
                in.pivotRestarted = p.restarted;
                in.pivotPositionDeg = p.at;
                in.pivotVelocityDegPerSec = p.speed;
            }

            @Override public void setPivotAngle(double degrees) { p.told = "position"; }
            @Override public void setPivotNeutral() { p.told = "neutral"; }
            @Override public void setPivotGains(double kP, double kI, double kD, double kG) { p.settings.add("gains"); }
            @Override public void setPivotMotionProfile(double velocity, double acceleration) { p.settings.add("profile"); }
            @Override public void setPivotProfileTolerance(double degrees) { p.settings.add("tolerance"); }
            @Override public void setPivotSoftLimits(double min, double max) { p.set(min, max); }

            @Override
            public void setCurrentLimits(double pivotSupply, double pivotStator, double rollerSupply, double rollerStator) {
                p.limits(pivotSupply, pivotStator);
            }
        });
        p.periodic = it::periodic;
        p.goTo = it::setPivotAngle;
        p.target = it::getPivotTargetDegrees;
        p.zeroLost = it::isZeroLost;
        return it;
    }

    private Climber climber() {
        Part p = add(new Part("climber", ClimberConstants.MIN_POSITION, ClimberConstants.MAX_POSITION,
            ClimberConstants.RETRACTED, false));
        Climber it = new Climber(new ClimberIO() {
            @Override
            public void updateInputs(ClimberIOInputs in) {
                in.connected = true;
                in.restarted = p.restarted;
                in.positionRotations = p.at;
                in.velocityRps = p.speed;
            }

            @Override public void setPosition(double rotations) { p.told = "position"; }
            @Override public void setNeutral() { p.told = "neutral"; }
            @Override public void setGains(double kP, double kI, double kD) { p.settings.add("gains"); }
            @Override public void setCurrentLimits(double supply, double stator) { p.limits(supply, stator); }
            @Override public void setSoftLimits(double min, double max) { p.set(min, max); }
        });
        p.periodic = it::periodic;
        p.goTo = it::setPosition;
        p.target = it::getTargetRotations;
        p.zeroLost = it::isZeroLost;
        return it;
    }
}
