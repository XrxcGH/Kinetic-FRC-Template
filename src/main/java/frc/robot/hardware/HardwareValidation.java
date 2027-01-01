package frc.robot.hardware;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;

import frc.robot.Constants.VisionConstants;
import frc.robot.hardware.HardwareSelection.MechanismInputs;
import frc.robot.hardware.HardwareSelection.Quantity;
import frc.robot.hardware.HardwareSelection.SwerveInputs;
import frc.robot.hardware.Resolved.MechanismValues;
import frc.robot.hardware.Resolved.Source;
import frc.robot.hardware.Resolved.SwerveValues;
import frc.robot.hardware.Resolved.Value;

/**
 * Checks a {@link HardwareSelection} and returns every problem at once, each
 * naming the field to change. It runs in a unit test against the shipped
 * {@code Constants}, so the build fails, and at robot start, before anything
 * is built, where errors stop the robot code with the full list.
 *
 * <p>Nothing here throws on a bad selection; {@link Result#throwIfErrors()} is
 * the one place a list of errors becomes an exception.
 */
public final class HardwareValidation {

    private HardwareValidation() {}

    /** How serious a problem is. */
    public enum Level {
        /** The robot code refuses to start. */
        ERROR,
        /** Logged and raised as a warning alert; the robot runs. */
        WARNING,
        /** Logged at boot only: a value the team should know came from a default. */
        NOTE
    }

    /** One problem: its level, the field to change, and a message that says how. */
    public record Problem(Level level, String field, String message) {
        @Override
        public String toString() {
            String name = field.substring(field.lastIndexOf('.') + 1);
            return level + ": " + message + (message.contains(name) ? "" : " Change " + field + ".");
        }
    }

    /**
     * A live tunable's range, so a derived default outside it is reported with
     * its derivation (TunableSpec would refuse it anyway, with less to go on).
     *
     * @param key the tunable key, which is also the resolved value's key ("Arm/kV")
     */
    public record LiveRange(String key, double min, double max) {}

    /** Every problem found, in the order the checks ran. */
    public record Result(List<Problem> problems) {
        public Result {
            problems = List.copyOf(problems);
        }

        public List<Problem> at(Level level) {
            return problems.stream().filter(p -> p.level() == level).collect(Collectors.toList());
        }

        public List<Problem> errors() { return at(Level.ERROR); }

        public List<Problem> warnings() { return at(Level.WARNING); }

        public List<Problem> notes() { return at(Level.NOTE); }

        public boolean hasErrors() { return !errors().isEmpty(); }

        /** Throws with every error listed, so the Driver Station shows the whole list at once. */
        public void throwIfErrors() {
            List<Problem> errors = errors();
            if (!errors.isEmpty()) {
                throw new IllegalStateException("Hardware configuration has " + errors.size() + " error(s):\n  "
                    + errors.stream().map(Problem::message).collect(Collectors.joining("\n  ")));
            }
        }
    }

    /** Checks a selection against its live ranges ({@link LiveRanges}), outside a real robot. */
    public static Result check(HardwareSelection s) {
        return check(s, Derived.PATH_ACCELERATION);
    }

    /** {@link #check(HardwareSelection)} with another acceleration of the paths, so that a test has a fixed one. */
    static Result check(HardwareSelection s, double pathAcceleration) {
        Resolved r = Resolved.of(s);
        return check(r, LiveRanges.of(r), false, pathAcceleration);
    }

    /**
     * Checks a selection.
     *
     * @param ranges live tunable ranges to hold the resolved defaults to
     * @param real   true on a real robot, where simulation-only choices are errors
     */
    public static Result check(HardwareSelection s, List<LiveRange> ranges, boolean real) {
        return check(Resolved.of(s), ranges, real, Derived.PATH_ACCELERATION);
    }

    /** {@link #check(HardwareSelection, List, boolean)} on a selection already resolved, so it resolves once. */
    private static Result check(Resolved r, List<LiveRange> ranges, boolean real, double pathAcceleration) {
        HardwareSelection s = r.selection();
        List<Problem> out = new ArrayList<>();
        SwerveValues sw = r.swerve();
        Set<String> reported = new HashSet<>();

        checkAutoMotors(s, out, reported);
        checkSwerveHardware(s, sw, real, out, reported);
        checkVendorLibraries(s, sw, out);
        checkSwerveValues(s, sw, out, reported, pathAcceleration);
        checkMechanisms(r, out, reported);
        checkIntakeFamilies(s, out);
        checkLiveRanges(r, ranges, out);
        checkElectronics(s, out);
        return new Result(out);
    }

    private static void error(List<Problem> out, String field, String message) {
        out.add(new Problem(Level.ERROR, field, message));
    }

    private static void warn(List<Problem> out, String field, String message) {
        out.add(new Problem(Level.WARNING, field, message));
    }

    private static void note(List<Problem> out, String field, String message) {
        out.add(new Problem(Level.NOTE, field, message));
    }

    private static String fmt(double v) { return Resolved.fmt(v); }

    /**
     * {@link Derived#lowestSpeedForAutosMps}, rounded up to a number that {@link #fmt} prints whole, but never above the
     * free speed: the check above refuses that.
     */
    private static double enoughForAutos(Resolved.SwerveValues sw, double currentLimit, double massKg,
            double pathAcceleration) {
        double enough = Derived.lowestSpeedForAutosMps(sw.driveDcMotor(1).withReduction(sw.driveGearRatio().value()),
            currentLimit, sw.wheelRadiusMeters(), massKg, pathAcceleration);
        return Math.min(Math.ceil(1000.0 * enough), Math.floor(1000.0 * sw.theoreticalMaxSpeedMps())) / 1000.0;
    }

    // ------------------------------------------------------------------

    private static void checkAutoMotors(HardwareSelection s, List<Problem> out, Set<String> reported) {
        String onlySteer = " Only STEER_MOTOR accepts AUTO; ";
        if (s.driveMotor() == Motor.AUTO) {
            error(out, "Hardware.DRIVE_MOTOR", "Hardware.DRIVE_MOTOR = AUTO." + onlySteer
                + "name the drive motor that is bolted in.");
            reported.add("Hardware.DRIVE_MOTOR");
        }
        if (s.mechanismMotor() == Motor.AUTO) {
            error(out, "Hardware.MECHANISM_MOTOR", "Hardware.MECHANISM_MOTOR = AUTO." + onlySteer
                + "name the motor most mechanisms use.");
        }
        for (MechanismInputs m : s.mechanisms()) {
            if (m.motor() == Motor.AUTO && reported.add(m.motorField())) {
                error(out, m.motorField(), m.motorField() + " = AUTO." + onlySteer
                    + "use Hardware.MECHANISM_MOTOR or a motor.");
            }
        }
    }

    private static void checkSwerveHardware(HardwareSelection s, SwerveValues sw, boolean real,
            List<Problem> out, Set<String> reported) {
        SwerveModule module = s.swerveModule();
        Motor drive = s.driveMotor();
        Motor steer = sw.steerMotor();

        if (drive != Motor.AUTO) {
            if (!drive.isDriveMotor()) {
                error(out, "Hardware.DRIVE_MOTOR", "DRIVE_MOTOR = " + drive + " cannot drive a swerve wheel; "
                    + "it has no drive current limit. Use a drive motor.");
            } else if (!module.listsDrive(drive)) {
                warn(out, "Hardware.DRIVE_MOTOR", module + " does not list " + drive + " as a drive motor.");
            }
        }
        if (steer != Motor.AUTO) {
            if (!module.holdsSteer(steer)) {
                String usual = module.defaultSteer(drive == Motor.AUTO ? Motor.KRAKEN_X60 : drive).name();
                error(out, "Hardware.STEER_MOTOR", module + " steers with a " + usual + "; STEER_MOTOR = "
                    + steer + " does not fit.");
            } else if (!module.listsSteer(steer)) {
                warn(out, "Hardware.STEER_MOTOR", module + " does not list " + steer + " as a steer motor.");
            }
            if (drive != Motor.AUTO && drive.controller().library() != steer.controller().library()) {
                error(out, "Hardware.STEER_MOTOR", "DRIVE_MOTOR is " + family(drive) + "-family and STEER_MOTOR is "
                    + family(steer) + "-family; no module IO supports a mixed module.");
            }
        }

        ModuleRatio ratio = s.moduleRatio();
        if (!module.ratios().contains(ratio)) {
            reported.add("SwerveConstants.DRIVE_GEAR_RATIO");
            if (!module.hasCatalogRatios()) {
                error(out, "Hardware.MODULE_RATIO", "SWERVE_MODULE = " + module + " has no confirmed drive ratio. "
                    + "Set MODULE_RATIO = CUSTOM and type DRIVE_GEAR_RATIO.");
            } else {
                String owners = ratio.modules().stream().filter(m -> m != module && m.hasCatalogRatios())
                    .map(Enum::name).sorted().collect(Collectors.joining(" and "));
                error(out, "Hardware.MODULE_RATIO", "MODULE_RATIO = " + ratio
                    + (owners.isEmpty() ? " is not a " + module + " ratio." : " belongs to " + owners + ", not "
                        + module + "."));
            }
        }

        AbsEncoder enc = sw.absEncoder();
        if (enc == null) {
            error(out, "Hardware.ABS_ENCODER", "SWERVE_MODULE = " + module
                + " has no default absolute encoder. Set Hardware.ABS_ENCODER.");
        } else if (enc == AbsEncoder.SPARK_DATA_PORT && steer != Motor.AUTO && !steer.controller().isSpark()) {
            error(out, "Hardware.ABS_ENCODER", "ABS_ENCODER = SPARK_DATA_PORT needs a SPARK steer controller.");
        } else if (enc == AbsEncoder.NONE) {
            String msg = "ABS_ENCODER = NONE has no absolute encoder: a real swerve cannot find its wheel angles. "
                + "It is for simulation only; use AUTO.";
            if (real) {
                error(out, "Hardware.ABS_ENCODER", msg);
            } else {
                warn(out, "Hardware.ABS_ENCODER", msg);
            }
        }

        if (s.gyro() == Gyro.NONE) {
            warn(out, "Hardware.GYRO", "GYRO = NONE: the heading comes from the wheels alone and drifts with "
                + "every scuff and bump, and field-relative driving and path autos drift with it. Fit a gyro "
                + "and name it in Hardware.GYRO.");
        }

        if (drive != Motor.AUTO && drive.isDriveMotor()
                && drive.pathPlannerName(Derived.usesFoc(s.phoenixPro(), drive)) == null) {
            warn(out, "Hardware.DRIVE_MOTOR", drive + " has no driveMotorType in the PathPlanner GUI; "
                + "settings.json keeps its old motor. The robot uses the in-code RobotConfig, so only the GUI "
                + "preview is affected.");
        }
    }

    private static String family(Motor m) {
        return m.controller() == Controller.TALONFX ? "TalonFX" : "SPARK";
    }

    private static void checkVendorLibraries(HardwareSelection s, SwerveValues sw, List<Problem> out) {
        Set<String> seen = new LinkedHashSet<>();
        if (s.driveMotor() != Motor.AUTO) {
            need(s, out, seen, "Hardware.DRIVE_MOTOR", "DRIVE_MOTOR = " + s.driveMotor(),
                s.driveMotor().controller().library());
        }
        if (sw.steerMotor() != Motor.AUTO) {
            need(s, out, seen, "Hardware.STEER_MOTOR", "STEER_MOTOR = " + sw.steerMotor(),
                sw.steerMotor().controller().library());
        }
        if (sw.absEncoder() != null) {
            need(s, out, seen, "Hardware.ABS_ENCODER", "ABS_ENCODER = " + sw.absEncoder(), sw.absEncoder().library());
        }
        need(s, out, seen, "Hardware.GYRO", "GYRO = " + s.gyro(), s.gyro().library());
        need(s, out, seen, "Hardware.VISION", "VISION = " + s.vision(), s.vision().library());
        need(s, out, seen, "Hardware.LEDS", "LEDS = " + s.leds(), s.leds().library());
        need(s, out, seen, "Hardware.GAME_PIECE_SENSOR", "GAME_PIECE_SENSOR = " + s.gamePieceSensor(),
            s.gamePieceSensor().library());
        for (MechanismInputs m : s.mechanisms()) {
            if (m.motor() != Motor.AUTO) {
                need(s, out, seen, m.motorField(), m.motorField() + " = " + m.motor(),
                    m.motor().controller().library());
            }
        }
    }

    /** A drive kV this far from the motor's datasheet number was probably typed for another robot. */
    private static final double KV_SEED_FRACTION = 0.15;

    private static void need(HardwareSelection s, List<Problem> out, Set<String> seen, String field, String what,
            VendorLibrary lib) {
        if (lib != null && !s.vendorLibraries().contains(lib) && seen.add(what)) {
            error(out, field, what + " needs " + lib.displayName() + " in vendordeps/.");
        }
    }

    private static void checkSwerveValues(HardwareSelection s, SwerveValues sw, List<Problem> out,
            Set<String> reported, double pathAcceleration) {
        SwerveModule module = s.swerveModule();
        SwerveInputs in = s.swerve();

        // Values neither typed nor derivable. Name why the preset could not supply them.
        Value g = sw.driveGearRatio();
        if (g.source() == Source.MISSING && reported.add(g.field())) {
            error(out, g.field(), "MODULE_RATIO = " + s.moduleRatio() + " needs " + g.field() + " typed.");
        }
        Value gs = sw.turnGearRatio();
        if (gs.source() == Source.MISSING) {
            error(out, gs.field(), "SWERVE_MODULE = " + module + " has no confirmed steer ratio ("
                + module.steerRatioStatus() + "). Type " + gs.field()
                + (module == SwerveModule.REV_MAXSWERVE
                    ? " (only the simulator uses it; REV's steer loop runs on the output encoder)." : "."));
        }
        Value d = sw.wheelDiameterMeters();
        if (d.source() == Source.MISSING) {
            error(out, d.field(), "SWERVE_MODULE = " + module + " has no confirmed wheel diameter ("
                + module.wheelStatus() + "). Measure the wheel and type " + d.field() + ".");
        } else if (d.source() == Source.DERIVED) {
            note(out, d.field(), d.field() + " is the " + module + " nominal " + fmt(d.value())
                + " m. Tread wears and odometry scales with it: measure a wheel and type it.");
        }
        for (Value v : sw.values()) {
            if (v.source() == Source.MISSING) {
                // A value whose motor is AUTO was already reported through the motor field.
                if (!v.basis().endsWith("not resolved") && reported.add(v.field()) && v != gs && v != d) {
                    error(out, v.field(), missing(v));
                }
            } else if (!(v.value() > 0.0) || !Double.isFinite(v.value())) {
                error(out, v.field(), v.field() + " = " + fmt(v.value()) + " must be a positive number.");
            }
        }

        // A typed ratio far from the catalog's is how a wrong module or a changed
        // pinion shows up. The typed value still wins.
        for (Value v : new Value[] {g, gs}) {
            if (v.disagrees()) {
                warn(out, v.field(), v.field() + " " + fmt(v.value()) + " typed is more than "
                    + Math.round(Resolved.DISAGREE_FRACTION * 100) + "% from the " + v.basis() + " ratio "
                    + fmt(v.derived()) + ". The typed value is used; check the module and its ratio.");
            }
        }

        // A kV is typed, so it does not follow a new motor or ratio by itself.
        warnAboutKv(out, sw.driveKv(), " until you have measured your own with SysId.");

        // A typed max speed may sit below free speed (a measured value), never above it.
        Value speed = sw.maxLinearSpeedMps();
        if (speed.source() == Source.TYPED && Double.isFinite(sw.theoreticalMaxSpeedMps())
                && speed.value() > sw.theoreticalMaxSpeedMps() * (1.0 + 1e-9)) {
            error(out, speed.field(), "MAX_LINEAR_SPEED_MPS " + fmt(speed.value()) + " is above the free speed "
                + fmt(sw.theoreticalMaxSpeedMps()) + " for " + s.driveMotor() + " on " + s.moduleRatio() + ".");
        }

        // PathPlanner takes a typed speed below free speed for friction, and plans with the force that is left.
        if (speed.source() == Source.TYPED && sw.driveMotor() != Motor.AUTO && sw.driveMotor().isDriveMotor()) {
            Value limit = sw.driveCurrentLimit();
            double enough = enoughForAutos(sw, limit.value(), in.robotMassKg(), pathAcceleration);
            double usual = sw.driveMotor().currentLimits().swerveDrive();
            // A higher limit does not repair a speed that is too low, so it is named only when somebody lowered it.
            String orLimit = limit.value() < usual && speed.value()
                    >= enoughForAutos(sw, usual, in.robotMassKg(), pathAcceleration)
                ? ", or type DRIVE_CURRENT_LIMIT " + fmt(usual) + " A, this motor's default" : "";
            if (speed.value() < enough) {
                warn(out, speed.field(), "MAX_LINEAR_SPEED_MPS " + fmt(speed.value()) + " is so low for DRIVE_CURRENT_LIMIT "
                    + fmt(limit.value()) + " A that PathPlanner cannot plan with " + fmt(pathAcceleration) + " m/s^2: it takes "
                    + "the difference to the free speed " + fmt(sw.theoreticalMaxSpeedMps()) + " for friction. PathPlanner autos and "
                    + "AutoAlign that accelerate about that fast will be slow, or not drive at all. Choreo plans its own paths, "
                    + "but the robot never drives faster than this number. "
                    + "Type AUTO, or at least " + fmt(enough) + orLimit + ".");
            }
        }

        // Typed current limits may lower the family default, never exceed the family ceiling.
        if (sw.driveMotor() != Motor.AUTO && sw.driveMotor().isDriveMotor()) {
            ceiling(out, sw.driveCurrentLimit(), sw.driveMotor().currentLimits().swerveDriveCeiling(),
                sw.driveMotor(), "drive limit");
        }
        if (sw.steerMotor() != Motor.AUTO) {
            ceiling(out, sw.steerCurrentLimit(), sw.steerMotor().currentLimits().swerveSteerCeiling(),
                sw.steerMotor(), "steer limit");
        }
        for (Motor m : new Motor[] {sw.driveMotor(), sw.steerMotor()}) {
            if (m != Motor.AUTO && m.isDriveMotor() && m.currentLimits().templateDefault()) {
                note(out, "Hardware.DRIVE_MOTOR", m.displayName()
                    + " current-limit defaults are the template's, with no vendor guidance behind them.");
                break;
            }
        }

        if (!(in.robotMassKg() > 0.0)) {
            warn(out, "SwerveConstants.ROBOT_MASS_KG", "ROBOT_MASS_KG is not set; weigh the robot with its "
                + "battery and bumpers and type it.");
        }
        Value moi = sw.robotMoi();
        if (moi.source() == Source.DERIVED) {
            warn(out, moi.field(), "ROBOT_MOI is the box estimate " + fmt(moi.value())
                + "; measure it or use SysId.");
        }
    }

    private static void warnAboutKv(List<Problem> out, Value kV, String until) {
        if (kV.source() == Source.TYPED && kV.hasSeed()
                && Math.abs(kV.value() - kV.derived()) > KV_SEED_FRACTION * kV.derived()) {
            warn(out, kV.field(), kV.field() + " " + fmt(kV.value()) + " is more than "
                + Math.round(KV_SEED_FRACTION * 100) + "% from " + fmt(kV.derived()) + ", the datasheet number for "
                + kV.basis() + ". If you changed the motor or the ratio, type " + fmt(kV.derived()) + until);
        }
    }

    /** The error for a value that has no number: why, and what to type. */
    private static String missing(Value v) {
        if (v.rule() == Resolved.Rule.TYPED_ONLY) {
            return v.field() + " is not typed. A kV, a cruise speed, and an acceleration are never derived: "
                + "type a number" + (v.hasSeed() ? " (the datasheet seed is " + fmt(v.derived())
                    + (v.unit().isEmpty() ? "" : " " + v.unit()) + ", from " + v.basis() + ")" : "") + ".";
        }
        return v.key() + " cannot be derived (" + v.basis() + "). Type " + v.field() + ".";
    }

    private static void ceiling(List<Problem> out, Value v, double ceiling, Motor m, String what) {
        if (Double.isFinite(ceiling) && v.value() > ceiling) {
            error(out, v.field(), m + " " + what + " " + fmt(v.value()) + " A (" + v.field() + ") is above the "
                + fmt(ceiling) + " A ceiling.");
        }
    }

    /** One intake IO drives both intake motors, so both must be on one controller family. */
    private static void checkIntakeFamilies(HardwareSelection s, List<Problem> out) {
        Motor pivot = null;
        Motor roller = null;
        for (MechanismInputs m : s.mechanisms()) {
            if (m.name().equals("IntakePivot")) {
                pivot = m.motor();
            } else if (m.name().equals("IntakeRoller")) {
                roller = m.motor();
            }
        }
        if (pivot == null || roller == null || pivot == Motor.AUTO || roller == Motor.AUTO) {
            return;
        }
        if ((pivot.controller() == Controller.TALONFX) != (roller.controller() == Controller.TALONFX)) {
            error(out, "IntakeConstants.ROLLER_MOTOR", "IntakeConstants.PIVOT_MOTOR is " + family(pivot)
                + "-family and ROLLER_MOTOR is " + family(roller) + "-family. One intake IO drives both "
                + "motors, so put both on TalonFX or both on SPARK.");
        }
    }

    private static void checkMechanisms(Resolved r, List<Problem> out, Set<String> reported) {
        for (MechanismValues mv : r.mechanisms()) {
            MechanismInputs m = mv.inputs();
            if (m.motor() == Motor.AUTO) {
                continue; // reported by checkAutoMotors; nothing else resolves without a motor
            }
            if (!(m.gearRatio() > 0.0) || !Double.isFinite(m.gearRatio())) {
                String f = m.gearRatioField() == null ? m.name() + " gear ratio" : m.gearRatioField();
                error(out, f, f + " = " + fmt(m.gearRatio()) + " must be a positive number of motor turns per "
                    + "output turn.");
                continue;
            }
            for (Value v : mv.values().values()) {
                if (v.source() == Source.MISSING || !Double.isFinite(v.value())) {
                    if (reported.add(v.field())) {
                        error(out, v.field(), missing(v));
                    }
                }
            }
            if (mv.has(Quantity.CRUISE)) {
                Value cruise = mv.cruise();
                if (cruise.source() == Source.TYPED && cruise.value() > mv.freeSpeed()) {
                    String u = m.outputUnit() + "/s";
                    warn(out, cruise.field(), cruise.field() + " " + fmt(cruise.value()) + " " + u
                        + " is above free speed " + fmt(mv.freeSpeed()) + " " + u
                        + "; the profile cannot be followed.");
                }
            }
            // SHOOT needs it: with a wrong one the turret lags behind a moving aim, and the piece is held.
            if (mv.name().equals("Turret")) {
                warnAboutKv(out, mv.kV(), ", and raise or lower TurretConstants.kP by the same factor. Then tune both.");
            }
            // The flywheel runs almost on kV alone: with a wrong one it never gets to its speed, and nothing is fed.
            if (mv.name().equals("Shooter")) {
                warnAboutKv(out, mv.kV(), ". Then tune it until the flywheel turns at the speed that it is asked for.");
            }
            if (mv.has(Quantity.STALL_CURRENT)) {
                Value stall = mv.stallCurrent();
                Value applied = mv.appliedCurrentLimit();
                if (applied != null && Double.isFinite(stall.value()) && stall.value() >= applied.value()) {
                    error(out, stall.field(), stall.key() + " " + fmt(stall.value()) + " A ("
                        + (stall.source() == Source.DERIVED ? "derived" : "typed in " + stall.field())
                        + ") is not below the " + fmt(applied.value()) + " A " + m.motor()
                        + (m.motor().controller().isSpark() ? " smart" : " stator") + " limit (" + applied.field()
                        + "), so a jammed roller, which pins at that limit, never trips it.");
                }
            }
            if (mv.has(Quantity.SUPPLY_LIMIT)) {
                double cap = m.motor().currentLimits().mechanismCeiling();
                Value supply = mv.supplyCurrentLimit();
                if (Double.isFinite(cap) && supply.value() > cap) {
                    error(out, supply.field(), m.motor() + (m.motor().controller().isSpark() ? " smart" : " supply")
                        + " limit " + fmt(supply.value()) + " A (" + supply.field() + ") is above the " + fmt(cap)
                        + " A ceiling.");
                }
            }
        }
    }

    private static void checkLiveRanges(Resolved r, List<LiveRange> ranges, List<Problem> out) {
        for (LiveRange range : ranges) {
            Value v = r.value(range.key());
            if (v == null || v.source() == Source.MISSING) {
                continue;
            }
            if (v.value() < range.min() || v.value() > range.max()) {
                error(out, v.field(), range.key() + " default " + fmt(v.value()) + " ("
                    + (v.source() == Source.DERIVED ? "derived: " + v.basis() : "typed in " + v.field())
                    + ") is outside its live range " + fmt(range.min()) + " to " + fmt(range.max()) + ".");
            }
        }
    }

    private static String cameraField(HardwareSelection s) {
        return "VisionConstants." + (s.vision() == VisionBackend.PHOTONVISION ? "PHOTON_CAMERA_NAMES" : "LIMELIGHT_NAMES");
    }

    private static void checkElectronics(HardwareSelection s, List<Problem> out) {
        List<String> cams = s.cameraNames();
        Set<String> seen = new HashSet<>();
        List<String> dupes = new ArrayList<>();
        for (String c : cams) {
            if (!seen.add(c)) {
                dupes.add(c);
            }
        }
        if (!dupes.isEmpty()) {
            Collections.sort(dupes);
            error(out, cameraField(s), "Camera names are duplicated: " + String.join(", ", dupes) + ".");
        }
        if (s.vision() != VisionBackend.NONE && cams.isEmpty()) {
            warn(out, cameraField(s), "VISION = " + s.vision() + " but no camera is listed; "
                + "vision will publish nothing. Add a camera or set VISION = NONE.");
        }
        boolean photon = s.vision() == VisionBackend.PHOTONVISION;
        int mountings = photon ? VisionConstants.PHOTON_ROBOT_TO_CAMERAS.length
            : VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA.length;
        if (s.vision() != VisionBackend.NONE && cams.size() != mountings) {
            warn(out, cameraField(s), cameraField(s) + " has " + cams.size() + " entries but VisionConstants."
                + (photon ? "PHOTON_ROBOT_TO_CAMERAS" : "LIMELIGHT_ROBOT_TO_CAMERA") + " has " + mountings
                + ". Give each camera one mounting.");
        }
        if (s.leds() != LedBackend.NONE && s.ledStripLength() < 0) {
            error(out, "LEDConstants.STRIP_LENGTH", "STRIP_LENGTH = " + s.ledStripLength()
                + " must be zero or more.");
        }
    }
}
