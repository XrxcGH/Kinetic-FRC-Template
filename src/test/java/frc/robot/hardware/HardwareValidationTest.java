package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

import frc.robot.hardware.HardwareSelection.Quantity;
import frc.robot.hardware.HardwareSelection.SwerveInputs;
import frc.robot.hardware.HardwareValidation.Level;
import frc.robot.hardware.HardwareValidation.LiveRange;
import frc.robot.hardware.HardwareValidation.Problem;
import frc.robot.hardware.HardwareValidation.Result;

/**
 * One case per rule of HardwareValidation, the
 * shipped Constants passing, and a sweep over every swerve combination.
 */
class HardwareValidationTest {

    private static final String CAMERAS = "VisionConstants.LIMELIGHT_NAMES";

    @Test
    void aProblemNamesAFieldThatExists() throws Exception {
        for (String name : new String[] {"LIMELIGHT_NAMES", "PHOTON_CAMERA_NAMES"}) {
            frc.robot.Constants.VisionConstants.class.getField(name);
        }
        var problem = new HardwareValidation.Problem(HardwareValidation.Level.ERROR, CAMERAS, "Two are called front.");
        assertTrue(problem.toString().contains(CAMERAS), problem.toString());
    }


    /** The shipped selection with every vendor present, so a test is about one thing. */
    private static HardwareSelection.Builder base() {
        HardwareSelection.Builder b = ReferenceRobot.selection().toBuilder();
        b.vendorLibraries = EnumSet.allOf(VendorLibrary.class);
        return b;
    }

    /**
     * The mechanism with every derivable field AUTO. A kV, a cruise speed, and
     * an acceleration are never derived, so they keep their typed values.
     */
    private static HardwareSelection.MechanismInputs allAuto(HardwareSelection.MechanismInputs m) {
        for (Quantity q : m.typed().keySet()) {
            if (q != Quantity.KV && q != Quantity.CRUISE && q != Quantity.ACCELERATION) {
                m = m.withTyped(q, Double.NaN);
            }
        }
        return m;
    }

    /** Every derivable swerve field AUTO, the shipped frame and mass, and a typed drive kV (never derived). */
    private static SwerveInputs autoSwerve() {
        return SwerveInputs.allAuto(0.62865, 0.62865, 68.0, 0.85, 0.85).withDriveKv(0.1);
    }

    private static String dump(Result r) {
        return r.problems().stream().map(Problem::toString).collect(Collectors.joining("\n"));
    }

    private static void assertError(Result r, String field, String fragment) {
        boolean found = r.errors().stream()
            .anyMatch(p -> p.field().equals(field) && p.message().contains(fragment));
        assertTrue(found, "expected an error on " + field + " containing \"" + fragment + "\", got:\n" + dump(r));
    }

    private static void assertWarning(Result r, String field, String fragment) {
        boolean found = r.warnings().stream()
            .anyMatch(p -> p.field().equals(field) && p.message().contains(fragment));
        assertTrue(found, "expected a warning on " + field + " containing \"" + fragment + "\", got:\n" + dump(r));
    }

    @Test
    void theHardwareInConstantsPasses() {
        // The same check the robot makes at boot, with the live ranges it uses.
        Result real = HardwareValidation.check(HardwareSelection.shipped(),
            LiveRanges.of(Resolved.shipped()), true);
        assertTrue(real.errors().isEmpty(), "Constants must describe a robot that boots:\n" + dump(real));
    }

    @Test
    void theReferenceRobotPassesWithoutAWarning() {
        Result r = HardwareValidation.check(ReferenceRobot.selection());
        assertTrue(r.errors().isEmpty(), dump(r));
        // The shipped elevator cruise of 20 in/s is under its 24.4 in/s free speed, so a new team sees no warning.
        assertTrue(r.warnings().stream().noneMatch(p -> p.field().equals("ElevatorConstants.MAX_VELOCITY")),
            "the shipped elevator cruise must be reachable:\n" + dump(r));
        assertTrue(r.warnings().stream().noneMatch(p -> p.field().equals("SwerveConstants.DRIVE_kV")), dump(r));
    }

    /** The number typed for one robot does not follow a new ratio or motor by itself. */
    @Test
    void aDriveKvFromAnotherRobotWarnsAndNamesTheNumberToType() {
        HardwareSelection.Builder b = base();
        b.moduleRatio = ModuleRatio.L1;
        assertWarning(HardwareValidation.check(b.build()), "SwerveConstants.DRIVE_kV", "type 0.1555");
        HardwareSelection.Builder neo = base();
        neo.driveMotor = Motor.NEO;
        neo.moduleRatio = ModuleRatio.L2;
        assertWarning(HardwareValidation.check(neo.build()), "SwerveConstants.DRIVE_kV", "type 0.136");
    }

    /** Without the right one the turret lags behind a moving aim, and SHOOT holds the piece. */
    @Test
    void aTurretKvFromAnotherRobotWarnsToo() {
        assertTrue(HardwareValidation.check(base().build()).warnings().stream()
            .noneMatch(p -> p.field().equals("TurretConstants.kV")));
        HardwareSelection.Builder b = base();
        b.mechanism("Turret", t -> t.withGearRatio(40.0));
        assertWarning(HardwareValidation.check(b.build()), "TurretConstants.kV", "TurretConstants.kP by the same factor");
    }

    /** With a kV that is too small the flywheel never gets to its speed, and the robot never shoots. */
    @Test
    void aShooterKvFromAnotherRobotWarnsToo() {
        assertTrue(HardwareValidation.check(base().build()).warnings().stream()
            .noneMatch(p -> p.field().equals("ShooterConstants.kV")));
        HardwareSelection.Builder b = base();
        b.mechanism("Shooter", s -> s.withGearRatio(1.5));
        assertWarning(HardwareValidation.check(b.build()), "ShooterConstants.kV", "type 0.18");
    }

    @Test
    void aBootErrorStopsTheRobotCode() {
        HardwareSelection.Builder b = base();
        b.driveMotor = Motor.NEO_550;
        var stop = assertThrows(IllegalStateException.class, () -> HardwareStartup.check(Resolved.of(b.build()), false));
        assertTrue(stop.getMessage().contains("NEO_550"), stop.getMessage());
    }

    /** A SPARK has one limit, and the dashboard must not send a student with a hot motor to the other one. */
    @Test
    void theCurrentLimitTextsFitTheMotorController() {
        HardwareSelection.Builder b = base();
        for (var m : ReferenceRobot.selection().mechanisms()) {
            b.mechanism(m.name(), x -> x.withMotor(Motor.NEO));
        }
        Resolved neo = Resolved.of(b.build());
        for (var m : ReferenceRobot.selection().mechanisms()) {
            String supply = m.typed().get(Quantity.SUPPLY_LIMIT).key();
            String stator = m.typed().get(Quantity.STATOR_LIMIT).key();
            assertEquals("text", ReferenceRobot.resolved().limitText(supply, "text"), "a TalonFX has both");
            assertEquals("text", ReferenceRobot.resolved().limitText(stator, "text"));
            assertTrue(neo.limitText(supply, "text").contains("protects the motor"), supply);
            assertTrue(neo.limitText(stator, "text").contains("Does NOTHING"), stator);
            assertTrue(neo.limitText(stator, "text").contains(supply), stator + " names the one that works");
        }
        assertTrue(neo.limitText("Intake/RollerSupplyCurrentLimit", "").contains("Intake/StallCurrent"));
    }

    /** Every mechanism has to use that text for its own two limits. */
    @Test
    void everyCurrentLimitUsesThatText() throws java.io.IOException {
        var key = java.util.regex.Pattern.compile("TunableSpec\\.number\\(\"((?!Swerve/)\\w+/\\w*CurrentLimit)\"");
        int limits = 0;
        try (var files = java.nio.file.Files.walk(java.nio.file.Path.of("src", "main", "java", "frc", "robot", "subsystems"))) {
            for (var file : files.filter(f -> f.toString().endsWith(".java")).toList()) {
                String source = java.nio.file.Files.readString(file);
                var m = key.matcher(source);
                while (m.find()) {
                    limits++;
                    assertTrue(source.contains("Resolved.currentLimitText(\"" + m.group(1) + "\""), m.group(1));
                }
            }
        }
        assertTrue(limits >= 2, "found only " + limits);
    }

    @Test
    void aRobotWithoutLightsIsAllowed() {
        HardwareSelection.Builder b = base();
        b.leds = LedBackend.NONE;
        Result r = HardwareValidation.check(b.build());
        assertFalse(r.hasErrors(), dump(r));
        assertTrue(BackendChoice.notBuiltYet(b.build()).isEmpty());
    }

    @Test
    void autoIsRefusedOutsideSteerMotor() {
        HardwareSelection.Builder b = base();
        b.mechanism("Arm", m -> m.withMotor(Motor.AUTO));
        b.driveMotor = Motor.AUTO;
        b.mechanismMotor = Motor.AUTO;
        Result r = HardwareValidation.check(b.build());
        assertError(r, "ArmConstants.MOTOR", "Only STEER_MOTOR accepts AUTO; use Hardware.MECHANISM_MOTOR");
        assertError(r, "Hardware.DRIVE_MOTOR", "AUTO");
        assertError(r, "Hardware.MECHANISM_MOTOR", "AUTO");
        assertEquals(1, r.errors().stream().filter(p -> p.field().equals("Hardware.DRIVE_MOTOR")).count(),
            "an AUTO drive motor is one error, not one per value it blocks:\n" + dump(r));

        HardwareSelection.Builder ok = base();
        ok.steerMotor = Motor.AUTO;
        assertFalse(HardwareValidation.check(ok.build()).hasErrors());
    }

    @Test
    void mixedVendorModuleIsRefused() {
        HardwareSelection.Builder b = base();
        b.driveMotor = Motor.KRAKEN_X60;
        b.steerMotor = Motor.NEO;
        assertError(HardwareValidation.check(b.build()), "Hardware.STEER_MOTOR",
            "DRIVE_MOTOR is TalonFX-family and STEER_MOTOR is SPARK-family");
    }

    @Test
    void maxSwerveSteersOnlyWithANeo550() {
        HardwareSelection.Builder b = base();
        b.swerveModule = SwerveModule.REV_MAXSWERVE;
        b.moduleRatio = ModuleRatio.MAXSWERVE_14T;
        b.driveMotor = Motor.NEO;
        b.steerMotor = Motor.KRAKEN_X60;
        b.swerve = autoSwerve().withTurnGearRatio(46.42);
        assertError(HardwareValidation.check(b.build()), "Hardware.STEER_MOTOR",
            "REV_MAXSWERVE steers with a NEO_550; STEER_MOTOR = KRAKEN_X60 does not fit.");

        b.steerMotor = Motor.AUTO;
        Result ok = HardwareValidation.check(b.build());
        assertFalse(ok.hasErrors(), dump(ok));
    }

    @Test
    void anUnlistedMotorOnlyWarns() {
        HardwareSelection.Builder b = base();
        b.driveMotor = Motor.KRAKEN_X44;
        Result r = HardwareValidation.check(b.build());
        assertFalse(r.hasErrors(), dump(r));
        assertWarning(r, "Hardware.DRIVE_MOTOR", "SDS_MK4I does not list KRAKEN_X44 as a drive motor.");
        assertWarning(r, "Hardware.DRIVE_MOTOR", "KRAKEN_X44 has no driveMotorType in the PathPlanner GUI");
    }

    @Test
    void aNeo550CannotDrive() {
        HardwareSelection.Builder b = base();
        b.driveMotor = Motor.NEO_550;
        assertError(HardwareValidation.check(b.build()), "Hardware.DRIVE_MOTOR", "cannot drive a swerve wheel");
    }

    @Test
    void aRatioFromAnotherModuleIsRefused() {
        HardwareSelection.Builder b = base();
        b.moduleRatio = ModuleRatio.R2;
        assertError(HardwareValidation.check(b.build()), "Hardware.MODULE_RATIO",
            "MODULE_RATIO = R2 belongs to SDS_MK5I and SDS_MK5N, not SDS_MK4I.");
    }

    @Test
    void customOnlyModulesNeedCustomAndTypedValues() {
        HardwareSelection.Builder b = base();
        b.swerveModule = SwerveModule.THRIFTY;
        b.moduleRatio = ModuleRatio.L3_PLUS;
        b.swerve = autoSwerve();
        Result r = HardwareValidation.check(b.build());
        assertError(r, "Hardware.MODULE_RATIO",
            "SWERVE_MODULE = THRIFTY has no confirmed drive ratio. Set MODULE_RATIO = CUSTOM and type DRIVE_GEAR_RATIO.");
        assertError(r, "SwerveConstants.TURN_GEAR_RATIO", "THRIFTY has no confirmed steer ratio");
        assertError(r, "SwerveConstants.WHEEL_DIAMETER_METERS", "THRIFTY has no confirmed wheel diameter");

        b.moduleRatio = ModuleRatio.CUSTOM;
        r = HardwareValidation.check(b.build());
        assertError(r, "SwerveConstants.DRIVE_GEAR_RATIO", "MODULE_RATIO = CUSTOM needs SwerveConstants.DRIVE_GEAR_RATIO");

        b.swerve = autoSwerve().withDriveGearRatio(6.0).withTurnGearRatio(25.0).withWheelDiameterMeters(0.1);
        r = HardwareValidation.check(b.build());
        assertFalse(r.hasErrors(), dump(r));
    }

    @Test
    void anUnconfirmedSteerRatioMustBeTyped() {
        HardwareSelection.Builder b = base();
        b.swerveModule = SwerveModule.SDS_MK5I;
        b.moduleRatio = ModuleRatio.R2;
        b.swerve = autoSwerve();
        assertError(HardwareValidation.check(b.build()), "SwerveConstants.TURN_GEAR_RATIO",
            "SDS_MK5I has no confirmed steer ratio (UNCONFIRMED)");
    }

    @Test
    void customModuleNeedsATypedEncoder() {
        HardwareSelection.Builder b = base();
        b.swerveModule = SwerveModule.CUSTOM;
        b.moduleRatio = ModuleRatio.CUSTOM;
        b.swerve = autoSwerve().withDriveGearRatio(6.0).withTurnGearRatio(20.0).withWheelDiameterMeters(0.1);
        assertError(HardwareValidation.check(b.build()), "Hardware.ABS_ENCODER", "Set Hardware.ABS_ENCODER");
        b.absEncoder = AbsEncoder.CANCODER;
        assertFalse(HardwareValidation.check(b.build()).hasErrors());
    }

    @Test
    void sparkDataPortNeedsASparkSteer() {
        HardwareSelection.Builder b = base();
        b.absEncoder = AbsEncoder.SPARK_DATA_PORT;
        assertError(HardwareValidation.check(b.build()), "Hardware.ABS_ENCODER",
            "ABS_ENCODER = SPARK_DATA_PORT needs a SPARK steer controller.");
    }

    @Test
    void noEncoderIsSimulationOnly() {
        HardwareSelection.Builder b = base();
        b.absEncoder = AbsEncoder.NONE;
        Result sim = HardwareValidation.check(b.build(), List.of(), false);
        assertFalse(sim.hasErrors());
        assertWarning(sim, "Hardware.ABS_ENCODER", "simulation only");
        assertError(HardwareValidation.check(b.build(), List.of(), true), "Hardware.ABS_ENCODER", "simulation only");
    }

    @Test
    void aNavxNeedsTheStudicaVendordep() {
        HardwareSelection.Builder b = base();
        b.vendorLibraries.remove(VendorLibrary.STUDICA);
        b.gyro = Gyro.NAVX;
        assertError(HardwareValidation.check(b.build()), "Hardware.GYRO", "GYRO = NAVX needs Studica in vendordeps/.");
    }

    @Test
    void noGyroIsAWarningNotAnError() {
        HardwareSelection.Builder b = base();
        b.gyro = Gyro.NONE;
        Result r = HardwareValidation.check(b.build());
        assertFalse(r.hasErrors(), dump(r));
        assertWarning(r, "Hardware.GYRO", "heading comes from the wheels");
    }

    @Test
    void aMissingVendordepIsNamed() {
        HardwareSelection.Builder b = base();
        b.vendorLibraries = EnumSet.of(VendorLibrary.REVLIB, VendorLibrary.PHOTONLIB);
        Result r = HardwareValidation.check(b.build());
        assertError(r, "Hardware.LEDS", "LEDS = CANDLE needs Phoenix6 in vendordeps/.");
        assertError(r, "Hardware.GYRO", "GYRO = PIGEON2 needs Phoenix6 in vendordeps/.");
        assertError(r, "ArmConstants.MOTOR", "needs Phoenix6");

        // A REV-only robot with no CTRE device needs no Phoenix.
        HardwareSelection.Builder rev = base();
        rev.vendorLibraries = EnumSet.of(VendorLibrary.REVLIB);
        rev.swerveModule = SwerveModule.REV_MAXSWERVE;
        rev.moduleRatio = ModuleRatio.MAXSWERVE_14T;
        rev.driveMotor = Motor.NEO;
        rev.steerMotor = Motor.AUTO;
        rev.swerve = autoSwerve().withTurnGearRatio(46.42);
        rev.gyro = Gyro.ADIS16470;
        rev.leds = LedBackend.ADDRESSABLE;
        rev.vision = VisionBackend.LIMELIGHT;
        rev.allMechanisms(Motor.NEO);
        Result ok = HardwareValidation.check(rev.build());
        assertFalse(ok.hasErrors(), dump(ok));
    }

    @Test
    void aTypedMaxSpeedAboveFreeSpeedIsRefused() {
        HardwareSelection.Builder b = base();
        b.swerve = autoSwerve().withMaxLinearSpeedMps(6.5);
        assertError(HardwareValidation.check(b.build()), "SwerveConstants.MAX_LINEAR_SPEED_MPS",
            "MAX_LINEAR_SPEED_MPS 6.5 is above the free speed 5.958 for KRAKEN_X60 on L3_PLUS.");
        b.swerve = autoSwerve().withMaxLinearSpeedMps(5.9);
        assertFalse(HardwareValidation.check(b.build()).hasErrors(), "a measured speed below free speed is fine");
    }

    /** How long PathPlanner plans for 3 m with 4 m/s^2, with this top speed and current limit. */
    private static double plannedSec(SwerveInputs in) {
        HardwareSelection.Builder b = base();
        b.swerve = in;
        var sw = Resolved.of(b.build()).swerve();
        ModuleConfig module = new ModuleConfig(sw.wheelRadiusMeters(), sw.maxLinearSpeedMps().value(), 1.1,
            sw.driveDcMotor(1).withReduction(sw.driveGearRatio().value()), sw.driveCurrentLimit().value(), 1);
        Translation2d[] wheels = {new Translation2d(0.31, 0.31), new Translation2d(0.31, -0.31),
            new Translation2d(-0.31, 0.31), new Translation2d(-0.31, -0.31)};
        var points = PathPlannerPath.waypointsFromPoses(new Pose2d(2, 4, Rotation2d.kZero), new Pose2d(5, 4, Rotation2d.kZero));
        return new PathPlannerPath(points, new PathConstraints(3.0, 4.0, 9.0, 12.0), new IdealStartingState(0.0, Rotation2d.kZero),
            new GoalEndState(0.0, Rotation2d.kZero))
            .getIdealTrajectory(new RobotConfig(68.0, 8.19, module, wheels)).get().getTotalTimeSeconds();
    }

    /** The paths of these tests are planned with 4 m/s^2, whatever the team types for PATH_ACCELERATION. */
    private static final double ACCELERATION = 4.0;

    /** PathPlanner takes the missing speed for friction, so autos get slow long before they do not run at all. */
    @Test
    void aTypedMaxSpeedThatMakesTheAutosSlowIsWarnedAbout() {
        for (double amps : new double[] {90.0, 60.0, 40.0}) {
            SwerveInputs auto = autoSwerve().withDriveCurrentLimit(amps);
            double free = 5.958;
            double best = plannedSec(auto);
            for (double part = 0.999; part > 0.7; part -= 0.01) {
                SwerveInputs typed = auto.withMaxLinearSpeedMps(part * free);
                double sec = plannedSec(typed);
                HardwareSelection.Builder b = base();
                b.swerve = typed;
                Result result = HardwareValidation.check(b.build(), ACCELERATION);
                boolean warned = result.warnings().stream().anyMatch(p -> p.field().equals("SwerveConstants.MAX_LINEAR_SPEED_MPS"));
                String what = String.format("%.0f A, %.1f %%: %.2f s instead of %.2f", amps, part * 100, sec, best);
                assertFalse(result.hasErrors(), what);
                if (sec < 0.02 || sec > 1.15 * best) {
                    assertTrue(warned, what);
                    assertWarning(result, "SwerveConstants.MAX_LINEAR_SPEED_MPS", "DRIVE_CURRENT_LIMIT");
                } else if (plannedSec(auto.withMaxLinearSpeedMps((part - 0.01) * free)) < 1.02 * best) {
                    assertFalse(warned, what + ", also with 1 % less");
                }
            }
        }
        assertFalse(HardwareValidation.check(base().build()).warnings().stream()
            .anyMatch(p -> p.field().equals("SwerveConstants.MAX_LINEAR_SPEED_MPS")), "AUTO");
    }

    /** The warning about a typed top speed, or "" when there is none. */
    private static String speedWarning(SwerveInputs in) {
        HardwareSelection.Builder b = base();
        b.swerve = in;
        return HardwareValidation.check(b.build(), ACCELERATION).warnings().stream()
            .filter(p -> p.field().equals("SwerveConstants.MAX_LINEAR_SPEED_MPS")).map(Problem::message).findFirst().orElse("");
    }

    /** The speed that the warning says to type, exactly as it is printed. */
    private static double namedSpeed(SwerveInputs in) {
        String text = speedWarning(in.withMaxLinearSpeedMps(3.0));
        var number = java.util.regex.Pattern.compile("at least ([0-9.]*[0-9])").matcher(text);
        assertTrue(number.find(), "it must say which speed is enough: " + text);
        return Double.parseDouble(number.group(1));
    }

    @Test
    void theSpeedThatTheWarningNamesIsEnough() {
        for (double kg : new double[] {25, 45, 50, 55, 60, 68}) {
            for (double amps : new double[] {5, 20, 40, 50, 80, 90, 120}) {
                SwerveInputs in = autoSwerve().withRobotMassKg(kg).withDriveCurrentLimit(amps);
                double enough = namedSpeed(in);
                assertTrue(enough <= 5.958, "the check refuses more than the free speed: " + enough);
                String what = kg + " kg, " + amps + " A: " + enough;
                HardwareSelection.Builder b = base();
                b.swerve = in;
                var sw = Resolved.of(b.build()).swerve();
                double exact = Derived.lowestSpeedForAutosMps(sw.driveDcMotor(1).withReduction(sw.driveGearRatio().value()),
                    amps, sw.wheelRadiusMeters(), kg, ACCELERATION);
                assertTrue(enough >= Math.min(exact, 5.958), what + " is rounded up, not down, from " + exact);
                assertEquals("", speedWarning(in.withMaxLinearSpeedMps(enough)), what);
                assertFalse(speedWarning(in.withMaxLinearSpeedMps(enough - 0.01)).isEmpty(), what + " is the lowest one");
            }
        }
        // A light robot needs less force, so its speed may be lower. A robot too weak for its paths still gets a number.
        assertTrue(namedSpeed(autoSwerve().withRobotMassKg(45)) < namedSpeed(autoSwerve()) - 0.1);
        assertEquals("", speedWarning(autoSwerve().withDriveCurrentLimit(20).withMaxLinearSpeedMps(0.995 * 5.958)), "a weak robot");
    }

    /** More current does not repair a speed that is too low, so the warning offers it only where it helps. */
    @Test
    void theWarningOffersTheCurrentLimitOnlyWhereItHelps() {
        String text = speedWarning(autoSwerve().withDriveCurrentLimit(40).withMaxLinearSpeedMps(5.2));
        assertTrue(text.contains("Type AUTO") && text.contains("DRIVE_CURRENT_LIMIT 90 A"), text);
        assertEquals("", speedWarning(autoSwerve().withDriveCurrentLimit(90).withMaxLinearSpeedMps(5.2)), "as it says");
        for (double amps : new double[] {40, 90, 120}) {
            text = speedWarning(autoSwerve().withDriveCurrentLimit(amps).withMaxLinearSpeedMps(3.2));
            assertTrue(text.contains("Type AUTO"), text);
            assertFalse(text.contains("motor's default"), text);
        }
        text = speedWarning(autoSwerve().withMaxLinearSpeedMps(3.2));
        assertFalse(text.contains("motor's default"), "it has the default already: " + text);
    }

    @Test
    void aTypedCurrentLimitAboveTheFamilyCeilingIsRefused() {
        HardwareSelection.Builder b = base();
        b.allMechanisms(Motor.KRAKEN_X60);
        b.mechanism("Indexer", m -> m.withMotor(Motor.NEO_550).withTyped(Quantity.SUPPLY_LIMIT, 40.0));
        assertError(HardwareValidation.check(b.build()), "IndexerConstants.SUPPLY_CURRENT_LIMIT",
            "NEO_550 smart limit 40 A (IndexerConstants.SUPPLY_CURRENT_LIMIT) is above the 30 A ceiling.");

        HardwareSelection.Builder neo = base();
        neo.driveMotor = Motor.NEO;
        neo.swerve = autoSwerve().withDriveCurrentLimit(90.0);
        assertError(HardwareValidation.check(neo.build()), "SwerveConstants.DRIVE_CURRENT_LIMIT",
            "above the 80 A ceiling");
    }

    @Test
    void aDerivedDefaultOutsideItsLiveRangeNamesTheDerivation() {
        HardwareSelection.Builder b = base();
        b.swerve = autoSwerve();
        Result r = HardwareValidation.check(b.build(),
            List.of(new LiveRange("Swerve/DriveCurrentLimit", 20.0, 80.0)), false);
        assertError(r, "SwerveConstants.DRIVE_CURRENT_LIMIT",
            "Swerve/DriveCurrentLimit default 90 (derived: Kraken X60 default) is outside its live range 20 to 80.");

        // A typed value outside its range names the field to edit. The arm's kV
        // range tops out at twice the 7.2 datasheet seed, rounded up to 15.
        HardwareSelection.Builder typed = base();
        typed.mechanism("Arm", m -> m.withTyped(Quantity.KV, 20.0));
        assertError(HardwareValidation.check(typed.build()), "ArmConstants.kV",
            "Arm/kV default 20 (typed in ArmConstants.kV) is outside its live range 0 to 15.");
    }

    @Test
    void aJamThresholdAtOrAboveTheRollerLimitIsRefused() {
        HardwareSelection.Builder b = base();
        b.mechanism("IntakePivot", m -> m.withMotor(Motor.NEO));
        b.mechanism("IntakeRoller", m -> allAuto(m.withMotor(Motor.NEO)));
        assertFalse(HardwareValidation.check(b.build()).hasErrors(), "the derived 30 A sits below the 40 A limit");

        // The old typed 45 A on a NEO roller: a jam pins at 40 A and never trips it.
        b.mechanism("IntakeRoller", m -> m.withTyped(Quantity.STALL_CURRENT, 45.0));
        assertError(HardwareValidation.check(b.build()), "IntakeConstants.ROLLER_STALL_CURRENT_AMPS",
            "Intake/StallCurrent 45 A (typed in IntakeConstants.ROLLER_STALL_CURRENT_AMPS) is not below the 40 A NEO "
                + "smart limit (IntakeConstants.ROLLER_SUPPLY_CURRENT_LIMIT)");

        // On a TalonFX the stator limit is the one a jam pins at.
        HardwareSelection.Builder kraken = base();
        kraken.mechanism("IntakeRoller", m -> m.withTyped(Quantity.STALL_CURRENT, 60.0));
        assertError(HardwareValidation.check(kraken.build()), "IntakeConstants.ROLLER_STALL_CURRENT_AMPS",
            "not below the 60 A KRAKEN_X60 stator limit");
    }

    /**
     * A SPARK has one current limit, and the boot check holds the SUPPLY field
     * to the motor's ceiling (above). So every SPARK mechanism IO must apply
     * the supply value, both at construction and on a live edit
     * (setCurrentLimits), and never the stator value, which no check caps on a
     * SPARK. Read from the source, so the check does not depend on the REV jar.
     */
    @Test
    void everySparkMechanismAppliesTheSupplyValueTheCeilingCheckValidated() throws Exception {
        java.nio.file.Path subsystems = java.nio.file.Path.of("src", "main", "java", "frc", "robot", "subsystems");
        java.util.regex.Pattern call = java.util.regex.Pattern.compile("smartCurrentLimit\\(([^;\\n]*?)\\)\\s*[;\\n]");
        List<String> problems = new ArrayList<>();
        int mechanisms = 0;
        try (var files = java.nio.file.Files.walk(subsystems)) {
            for (java.nio.file.Path f : (Iterable<java.nio.file.Path>) files::iterator) {
                String name = f.getFileName().toString();
                if (!name.endsWith("IONeo.java") || name.equals("ModuleIONeo.java")) {
                    continue; // the swerve limits have their own keys and ceilings
                }
                mechanisms++;
                String src = java.nio.file.Files.readString(f);
                java.util.regex.Matcher m = call.matcher(src);
                int calls = 0;
                while (m.find()) {
                    calls++;
                    String arg = m.group(1);
                    if (!arg.toLowerCase().contains("supply") || arg.toLowerCase().contains("stator")) {
                        problems.add(name + ": smartCurrentLimit(" + arg + ")");
                    }
                }
                if (calls < 2) {
                    problems.add(name + ": expected a smart limit at construction and in setCurrentLimits, found "
                        + calls);
                }
            }
        }
        assertTrue(mechanisms > 0, "this test found no SPARK mechanism to look at");
        assertTrue(problems.isEmpty(), String.join("\n", problems));
    }

    /** An untyped kV is an error that names the datasheet seed, never a derived gain. */
    @Test
    void anUntypedKvIsAnErrorThatNamesTheSeed() {
        HardwareSelection.Builder b = base();
        b.mechanism("Arm", m -> m.withTyped(Quantity.KV, Double.NaN));
        assertError(HardwareValidation.check(b.build()), "ArmConstants.kV",
            "the datasheet seed is 7.2 V per mechanism rot/s");
        b = base();
        b.swerve = autoSwerve().withDriveKv(Double.NaN);
        assertError(HardwareValidation.check(b.build()), "SwerveConstants.DRIVE_kV", "never derived");
    }

    /** A typed ratio more than 5% from the catalog's is a warning; the typed value still wins. */
    @Test
    void aTypedRatioFarFromTheCatalogIsAWarning() {
        HardwareSelection.Builder b = base();
        b.swerve = autoSwerve().withDriveGearRatio(6.0);
        Result r = HardwareValidation.check(b.build());
        assertFalse(r.hasErrors(), dump(r));
        assertWarning(r, "SwerveConstants.DRIVE_GEAR_RATIO", "more than 5%");
        b.swerve = autoSwerve().withDriveGearRatio(5.5);
        Result close = HardwareValidation.check(b.build());
        assertTrue(close.warnings().stream().noneMatch(p -> p.field().equals("SwerveConstants.DRIVE_GEAR_RATIO")),
            dump(close));
    }

    /** One name without a mounting used to stop PhotonVision's code at boot with an index error. */
    @Test
    void eachCameraNeedsAMounting() {
        HardwareSelection.Builder b = base();
        // One name more than there are mountings in Constants, however many that is.
        int photon = frc.robot.Constants.VisionConstants.PHOTON_ROBOT_TO_CAMERAS.length;
        b.cameraNames = IntStream.rangeClosed(0, photon).mapToObj(i -> "camera" + i).toList();
        b.vision = VisionBackend.PHOTONVISION;
        assertWarning(HardwareValidation.check(b.build()), "VisionConstants.PHOTON_CAMERA_NAMES",
            "has " + (photon + 1) + " entries but VisionConstants.PHOTON_ROBOT_TO_CAMERAS has " + photon);
        int limelight = frc.robot.Constants.VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA.length;
        b.cameraNames = IntStream.rangeClosed(0, limelight).mapToObj(i -> "camera" + i).toList();
        b.vision = VisionBackend.LIMELIGHT;
        assertWarning(HardwareValidation.check(b.build()), "VisionConstants.LIMELIGHT_NAMES",
            "has " + (limelight + 1) + " entries but VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA has " + limelight);
    }

    @Test
    void camerasAndMassAndMoi() {
        HardwareSelection.Builder b = base();
        b.cameraNames = new ArrayList<>(List.of("front", "front"));
        assertError(HardwareValidation.check(b.build()), CAMERAS, "duplicated: front");
        b.cameraNames = new ArrayList<>();
        assertWarning(HardwareValidation.check(b.build()), CAMERAS, "no camera is listed");
        b.vision = VisionBackend.NONE;
        assertTrue(HardwareValidation.check(b.build()).warnings().stream()
            .noneMatch(p -> p.field().equals(CAMERAS)));

        HardwareSelection.Builder m = base();
        m.swerve = autoSwerve();
        assertWarning(HardwareValidation.check(m.build()), "SwerveConstants.ROBOT_MOI",
            "ROBOT_MOI is the box estimate 8.188; measure it or use SysId.");
        m.swerve = autoSwerve().withRobotMassKg(Double.NaN).withRobotMoi(6.0);
        assertWarning(HardwareValidation.check(m.build()), "SwerveConstants.ROBOT_MASS_KG", "not set");
    }

    @Test
    void aNominalWheelIsANote() {
        HardwareSelection.Builder b = base();
        b.swerve = autoSwerve();
        Result r = HardwareValidation.check(b.build());
        assertTrue(r.notes().stream().anyMatch(p -> p.field().equals("SwerveConstants.WHEEL_DIAMETER_METERS")),
            dump(r));
    }

    @Test
    void throwIfErrorsListsEveryError() {
        HardwareSelection.Builder b = base();
        b.vendorLibraries.remove(VendorLibrary.STUDICA);
        b.gyro = Gyro.NAVX;
        b.moduleRatio = ModuleRatio.R2;
        IllegalStateException e = assertThrows(IllegalStateException.class,
            () -> HardwareValidation.check(b.build()).throwIfErrors());
        assertTrue(e.getMessage().contains("GYRO = NAVX") && e.getMessage().contains("MODULE_RATIO = R2"),
            e.getMessage());
        HardwareValidation.check(base().build()).throwIfErrors();
    }

    /**
     * Every combination of drive, steer, module, ratio, encoder, gyro, and
     * Phoenix Pro, with every mechanism motor: validation never throws, and a
     * combination that passes resolves every value to a finite, positive number
     * under its family ceiling.
     */
    @Test
    void everyComboValidatesAndPassingCombosResolveCleanly() {
        int passing = 0;
        int total = 0;
        List<String> problems = new ArrayList<>();
        for (Motor drive : Motor.values()) {
            for (Motor steer : Motor.values()) {
                for (SwerveModule module : SwerveModule.values()) {
                    for (ModuleRatio ratio : ModuleRatio.values()) {
                        for (AbsEncoder enc : AbsEncoder.values()) {
                            for (Gyro gyro : Gyro.values()) {
                                for (boolean pro : new boolean[] {false, true}) {
                                    HardwareSelection.Builder b = base();
                                    b.driveMotor = drive;
                                    b.steerMotor = steer;
                                    b.swerveModule = module;
                                    b.moduleRatio = ratio;
                                    b.absEncoder = enc;
                                    b.gyro = gyro;
                                    b.phoenixPro = pro;
                                    // Type what a CUSTOM or UNCONFIRMED module needs, so the sweep
                                    // reaches the motor and encoder rules.
                                    b.swerve = autoSwerve()
                                        .withDriveGearRatio(ratio == ModuleRatio.CUSTOM ? 6.0 : Double.NaN)
                                        .withTurnGearRatio(Double.isFinite(module.steerRatio()) ? Double.NaN : 20.0)
                                        .withWheelDiameterMeters(
                                            Double.isFinite(module.nominalWheelDiameterMeters()) ? Double.NaN : 0.1)
                                        .withRobotMoi(6.0);
                                    HardwareSelection s = b.build();
                                    total++;
                                    Result r = HardwareValidation.check(s);
                                    if (r.hasErrors()) {
                                        continue;
                                    }
                                    passing++;
                                    Resolved res = Resolved.of(s);
                                    for (Resolved.Value v : res.swerve().values()) {
                                        if (!(Double.isFinite(v.value()) && v.value() > 0)) {
                                            problems.add(drive + "/" + steer + "/" + module + "/" + ratio + ": "
                                                + v.key() + " = " + v.value());
                                        }
                                    }
                                    double drvCap = res.swerve().driveMotor().currentLimits().swerveDriveCeiling();
                                    if (res.swerve().driveCurrentLimit().value() > drvCap) {
                                        problems.add(drive + ": drive default over its ceiling");
                                    }
                                    if (!(res.swerve().theoreticalMaxSpeedMps() > 0)) {
                                        problems.add(drive + "/" + ratio + ": no theoretical speed");
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        for (Motor mech : Motor.values()) {
            if (mech == Motor.AUTO) {
                continue;
            }
            HardwareSelection.Builder b = base();
            b.allMechanisms(mech);
            // Every derivable mechanism field AUTO, as a team that only picks a motor would have it.
            b.mechanisms.replaceAll(HardwareValidationTest::allAuto);
            HardwareSelection s = b.build();
            Result r = HardwareValidation.check(s);
            total++;
            if (r.hasErrors()) {
                problems.add("MECHANISM_MOTOR = " + mech + " fails:\n" + dump(r));
                continue;
            }
            passing++;
            for (Resolved.MechanismValues m : Resolved.of(s).mechanisms()) {
                assertTrue(m.freeSpeed() > 0, m.name() + " free speed on " + mech);
                for (Resolved.Value v : m.values().values()) {
                    if (!(Double.isFinite(v.value()) && v.value() >= 0)) {
                        problems.add(mech + " " + v.key() + " = " + v.value());
                    }
                }
            }
        }
        assertTrue(problems.isEmpty(), String.join("\n", problems));
        assertTrue(passing > 100, "the sweep found only " + passing + " passing combinations of " + total);
        // Errors and warnings are the only levels a check can produce besides notes.
        assertEquals(3, Level.values().length);
    }
}
