package frc.robot.hardware;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import edu.wpi.first.wpilibj.Filesystem;

import frc.robot.Constants.LoggingConstants;
import frc.robot.Constants.LoggingConstants.Mode;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;

/**
 * The swerve encoder offsets and module inversions: where they come from, the
 * file the robot keeps them in, and the arithmetic of the Test-mode routine
 * that measures them.
 *
 * <h2>Where each value comes from</h2>
 * A typed value in {@code SwerveConstants.FRONT_LEFT} and the others wins (a
 * finite offset; {@code true} or {@code false} for an inversion). Then the
 * file. Then nothing: on a real robot a module with any value missing refuses
 * to drive, with a HIGH alert naming it. Nothing is ever defaulted to an offset
 * of 0 or an inversion of {@code false}. Simulation and replay ignore all of it
 * (the simulated module has no encoder, and replay reads logged angles).
 *
 * <h2>The file</h2>
 * {@value #FILE_NAME} under the operating directory ({@code /home/lvuser}
 * on the robot). Only the routine writes it, and only on a disabled real robot
 * in Test mode with no FMS. It is deliberately not WPILib
 * {@code Preferences}, which any dashboard can write over NetworkTables: an
 * offset is something the robot must not be able to disagree with its own code
 * about. The file records the drive and steer motor families it was measured
 * with. After a family change the offsets still apply (the encoders did not
 * move), but the inversions count as missing until the routine is run again,
 * because a TalonFX and a SPARK are not known to share a direction convention.
 *
 * <h2>The routine</h2>
 * See {@link Routine}: point the wheels forward (offsets), turn each a quarter
 * turn counterclockwise (steer inversions), point them forward again, push the
 * robot forward (drive inversions). Each inversion is read with the device's
 * own inversion switched off, against the absolute encoder for the steer and
 * against the push for the drive. The routine prints paste-ready lines so a
 * team can pin the numbers in source control.
 *
 * <p>This class does no device or file I/O except in {@link #load} and
 * {@link #write}, and reads no WPILib runtime state, so the tests can drive it
 * directly. {@code Swerve} wires it to the modules and the dashboard.
 */
public final class SwerveCalibration {

    private SwerveCalibration() {}

    /** The file, relative to the operating directory. */
    public static final String FILE_NAME = "calibration/swerve-offsets.json";

    /** The file's format number. A file with any other is treated as missing. */
    public static final int FORMAT = 1;

    /** Below this much wheel travel (rotations) a step counts as not measured. */
    public static final double MIN_TRAVEL_ROTATIONS = 0.05;
    /** A wheel further than this from its first "forward" was not straightened, so its push proves nothing. */
    public static final double MAX_OFF_FORWARD_DEG = 10.0;
    /** The encoder and the steer motor turn the same wheel; a bigger difference is a wrong gear ratio. */
    public static final double MAX_TRAVEL_MISMATCH = 0.2;
    /** A typed offset this close (rotations) to the stored one is the same: about 3.6 degrees of the wheel. */
    private static final double SAME_OFFSET = 0.01;
    /** A wheel nobody was asked to turn moved this far (rotations): the IDs are probably swapped. */
    private static final double OTHER_WHEEL = 0.1;

    /** What the alerts and prompts call the routine. */
    public static final String ROUTINE = "Calibrate swerve in Test mode";

    /** The four modules, in the order Swerve and RobotContainer use. */
    public enum Corner {
        FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT;

        /** The typed configuration in {@code SwerveConstants}. */
        public ModuleConfig config() { return SwerveConstants.MODULE_CONFIGS[ordinal()]; }

        /** The field a team pastes into. */
        public String field() { return "SwerveConstants." + name(); }

        /** The corner whose typed configuration this is. */
        public static Corner of(ModuleConfig cfg) {
            for (Corner c : values()) {
                if (c.config().equals(cfg)) {
                    return c;
                }
            }
            throw new IllegalArgumentException("Not one of SwerveConstants.MODULE_CONFIGS: " + cfg);
        }
    }

    /** Where an applied value came from. */
    public enum Source {
        TYPED("typed"), FILE("measured"), MISSING("missing");

        private final String word;

        Source(String word) { this.word = word; }

        public String word() { return word; }
    }

    /** One module as the routine measured it and the file stores it. */
    public record Measured(double offsetRotations, boolean driveInverted, boolean turnInverted) {}

    /** The file's contents. */
    public record Stored(String measuredAt, String gitSha, String driveMotor, String driveFamily,
            String steerMotor, String steerFamily, Map<Corner, Measured> modules) {}

    /** A loaded file, or the reason there is none ({@code stored} is then null). */
    public record Loaded(Stored stored, String problem) {}

    /** The motor family a calibration's inversions belong to. */
    public static String family(Motor m) {
        if (m == null || m.controller() == null) {
            return "";
        }
        return m.controller().isSpark() ? "SPARK" : "TALONFX";
    }

    // ==================================================================
    // What each module runs with
    // ==================================================================

    /**
     * What one module runs with. {@code null} inversions and a NaN offset are
     * missing. The {@code device*} methods give what to write into the devices
     * while a value is missing; the module is refused then, so those values
     * never steer or drive it.
     */
    public record Applied(Corner corner, double offsetRotations, Source offsetSource,
            Boolean driveInverted, Source driveSource, Boolean turnInverted, Source turnSource, String note) {

        public boolean complete() {
            return Double.isFinite(offsetRotations) && driveInverted != null && turnInverted != null;
        }

        public double deviceOffset() { return Double.isFinite(offsetRotations) ? offsetRotations : 0.0; }

        public boolean deviceDriveInverted() { return Boolean.TRUE.equals(driveInverted); }

        public boolean deviceTurnInverted() { return Boolean.TRUE.equals(turnInverted); }

        /** The missing values in words, or "" when complete. */
        public String missing() {
            List<String> out = new ArrayList<>();
            if (!Double.isFinite(offsetRotations)) {
                out.add("encoder offset");
            }
            if (driveInverted == null) {
                out.add("drive inversion");
            }
            if (turnInverted == null) {
                out.add("steer inversion");
            }
            return orList(out);
        }

        /** One line for the log: every value and its source. */
        public String describe() {
            return "offset " + (Double.isFinite(offsetRotations) ? fmt(offsetRotations) : "-") + " "
                + offsetSource.word() + ", driveInverted " + (driveInverted == null ? "-" : driveInverted) + " "
                + driveSource.word() + ", turnInverted " + (turnInverted == null ? "-" : turnInverted) + " "
                + turnSource.word() + (note.isEmpty() ? "" : " (" + note + ")");
        }
    }

    /**
     * Resolves one module: typed, then the file, then missing. Inversions,
     * typed or from the file, count only when they were measured with the
     * fitted motor family: a typed inversion carries its family in
     * {@link ModuleConfig#motorFamily()}, and one typed for the other family
     * (or with none) is missing, not a reason to fall back to the file.
     */
    public static Applied resolve(Corner corner, ModuleConfig typed, Stored file, String driveFamily,
            String steerFamily) {
        Measured m = file == null ? null : file.modules().get(corner);
        String note = "";

        double offset = Double.NaN;
        Source offsetSource = Source.MISSING;
        if (Double.isFinite(typed.encoderOffsetRotations())) {
            offset = typed.encoderOffsetRotations();
            offsetSource = Source.TYPED;
        } else if (m != null) {
            offset = m.offsetRotations();
            offsetSource = Source.FILE;
        }

        String typedFamily = typed.motorFamily() == null ? "" : typed.motorFamily();

        Boolean drive = null;
        Source driveSource = Source.MISSING;
        if (typed.driveInverted() != null) {
            if (typedFamily.equals(driveFamily)) {
                drive = typed.driveInverted();
                driveSource = Source.TYPED;
            }
        } else if (m != null && file.driveFamily().equals(driveFamily)) {
            drive = m.driveInverted();
            driveSource = Source.FILE;
        } else if (m != null) {
            note = "measured with " + file.driveFamily() + " drive motors, and " + driveFamily + " are fitted";
        }

        Boolean turn = null;
        Source turnSource = Source.MISSING;
        if (typed.turnInverted() != null) {
            if (typedFamily.equals(steerFamily)) {
                turn = typed.turnInverted();
                turnSource = Source.TYPED;
            }
        } else if (m != null && file.steerFamily().equals(steerFamily)) {
            turn = m.turnInverted();
            turnSource = Source.FILE;
        } else if (m != null) {
            note = (note.isEmpty() ? "" : note + "; ") + "measured with " + file.steerFamily()
                + " steer motors, and " + steerFamily + " are fitted";
        }
        if (drive == null && typed.driveInverted() != null || turn == null && typed.turnInverted() != null) {
            String why = typedFamily.isEmpty()
                ? "the inversions typed in " + corner.field() + " name no motor family; paste the line "
                    + ROUTINE + " prints"
                : "the inversions typed in " + corner.field() + " are for " + typedFamily + " motors, and "
                    + (typedFamily.equals(driveFamily) ? steerFamily : driveFamily) + " are fitted; measure "
                    + "them again, paste the new lines over the typed ones, and deploy";
            note = note.isEmpty() ? why : note + "; " + why;
        }
        return new Applied(corner, offset, offsetSource, drive, driveSource, turn, turnSource, note);
    }

    /**
     * Every module, and whether a missing value refuses the drive
     * ({@code enforced}, true only on a real robot).
     */
    public record Status(boolean enforced, List<Applied> modules, String fileProblem, List<String> warnings) {

        public Applied module(Corner c) { return modules.get(c.ordinal()); }

        /** True when this module must not be driven. */
        public boolean refuses(Corner c) { return enforced && !module(c).complete(); }

        /** True when any module must not be driven. */
        public boolean refusesAny() {
            for (Corner c : Corner.values()) {
                if (refuses(c)) {
                    return true;
                }
            }
            return false;
        }

        /** The HIGH alert's text, or "" when every module may drive. */
        public String refusal() {
            if (!refusesAny()) {
                return "";
            }
            List<String> parts = new ArrayList<>();
            for (Applied a : modules) {
                if (!a.complete()) {
                    parts.add(a.corner().name() + " has no " + a.missing()
                        + (a.note().isEmpty() ? "" : " (" + a.note() + ")") + ".");
                }
            }
            return "Swerve will not drive. " + String.join(" ", parts) + " Run " + ROUTINE
                + ", or type the values in SwerveConstants." + (fileProblem.isEmpty() ? "" : " " + fileProblem);
        }

        /** The MEDIUM alert's text, or "" when the measured values look consistent. */
        public String warning() { return String.join(" ", warnings); }

        /** Log metadata: each module and the file. */
        public Map<String, String> metadata() {
            Map<String, String> out = new LinkedHashMap<>();
            if (!enforced) {
                out.put("Hardware/Swerve/Calibration", "not used (simulation or replay)");
                return out;
            }
            out.put("Hardware/Swerve/Calibration", fileProblem.isEmpty() ? "loaded" : fileProblem);
            for (Applied a : modules) {
                out.put("Hardware/Swerve/Calibration/" + a.corner().name(), a.describe());
            }
            return out;
        }

        /** Console lines for the boot report. */
        public List<String> report() {
            List<String> out = new ArrayList<>();
            metadata().forEach((k, v) -> out.add(k.substring("Hardware/".length()) + " = " + v));
            return out;
        }
    }

    /**
     * Resolves all four modules against the typed configurations and a loaded
     * file, and runs the cross-checks on the measured values in use.
     *
     * @param enforced true on a real robot
     * @param expectedSteerInverted the module preset's usual steer inversion, or null
     */
    public static Status resolveAll(boolean enforced, ModuleConfig[] typed, Loaded loaded, String driveFamily,
            String steerFamily, String moduleName, Boolean expectedSteerInverted) {
        Stored file = loaded.stored();
        List<Applied> modules = new ArrayList<>();
        Map<Corner, Boolean> measuredTurn = new EnumMap<>(Corner.class);
        Map<Corner, Boolean> measuredDrive = new EnumMap<>(Corner.class);
        for (Corner c : Corner.values()) {
            Applied a = resolve(c, typed[c.ordinal()], file, driveFamily, steerFamily);
            modules.add(a);
            if (a.turnSource() == Source.FILE) {
                measuredTurn.put(c, a.turnInverted());
            }
            if (a.driveSource() == Source.FILE) {
                measuredDrive.put(c, a.driveInverted());
            }
        }
        List<String> warnings = new ArrayList<>();
        if (enforced) {
            String overruled = overruled(typed, file, driveFamily, steerFamily);
            if (!overruled.isEmpty()) {
                warnings.add(overruled);
            }
            warnings.addAll(crossCheck(measuredTurn, measuredDrive, moduleName, expectedSteerInverted));
        }
        return new Status(enforced, modules, enforced ? loaded.problem() : "", warnings);
    }

    /**
     * Which modules run with typed numbers that differ from the measured ones in the file, or "". Inversions that
     * were measured with other motors are not compared: they do not count for the fitted ones.
     */
    private static String overruled(ModuleConfig[] typed, Stored file, String driveFamily, String steerFamily) {
        List<String> names = new ArrayList<>();
        for (Corner c : Corner.values()) {
            Measured m = file == null ? null : file.modules().get(c);
            if (m == null) {
                continue;
            }
            ModuleConfig t = typed[c.ordinal()];
            boolean offset = Double.isFinite(t.encoderOffsetRotations())
                && Math.abs(wrap(t.encoderOffsetRotations() - m.offsetRotations())) > SAME_OFFSET;
            boolean drive = t.driveInverted() != null && file.driveFamily().equals(driveFamily)
                && t.driveInverted() != m.driveInverted();
            boolean turn = t.turnInverted() != null && file.steerFamily().equals(steerFamily)
                && t.turnInverted() != m.turnInverted();
            if (offset || drive || turn) {
                names.add(c.name());
            }
        }
        return names.isEmpty() ? "" : "The newest swerve calibration is NOT in use for " + String.join(", ", names)
            + ": the numbers typed in SwerveConstants count first, and they differ. Paste the lines that the robot "
            + "printed in the Driver Station console over them, and deploy. If those lines are gone, run " + ROUTINE
            + " again.";
    }

    /**
     * The cross-checks. A measured steer inversion that
     * disagrees with the preset's usual one is named. Four measured drive
     * inversions that are neither all the same nor left-and-right opposite mean
     * a wheel was probably pointed the wrong way. Neither overrides the
     * measurement.
     */
    public static List<String> crossCheck(Map<Corner, Boolean> turnInverted, Map<Corner, Boolean> driveInverted,
            String moduleName, Boolean expectedSteerInverted) {
        List<String> out = new ArrayList<>();
        if (expectedSteerInverted != null) {
            for (Map.Entry<Corner, Boolean> e : turnInverted.entrySet()) {
                if (!e.getValue().equals(expectedSteerInverted)) {
                    out.add(e.getKey().name() + " steer measured " + (e.getValue() ? "inverted" : "not inverted")
                        + "; " + moduleName + " modules are usually " + (expectedSteerInverted ? "inverted" : "not inverted")
                        + ". Re-run the steer step.");
                }
            }
        }
        if (driveInverted.size() == 4) {
            boolean fl = driveInverted.get(Corner.FRONT_LEFT);
            boolean fr = driveInverted.get(Corner.FRONT_RIGHT);
            boolean bl = driveInverted.get(Corner.BACK_LEFT);
            boolean br = driveInverted.get(Corner.BACK_RIGHT);
            boolean allSame = fl == fr && fr == bl && bl == br;
            boolean sidesOpposite = fl == bl && fr == br && fl != fr;
            if (!allSame && !sidesOpposite) {
                out.add("The four drive directions are neither all the same nor left and right opposite, so a "
                    + "wheel was probably pointed the wrong way during the drive step. Re-run " + ROUTINE + ".");
            }
        }
        return out;
    }

    // ==================================================================
    // This robot
    // ==================================================================

    private static Status boot;

    /**
     * What this robot booted with, loaded once: on a real robot the typed
     * values and the file, enforced; in simulation and replay the typed values
     * only, not enforced.
     */
    public static synchronized Status boot() {
        if (boot == null) {
            boolean real = LoggingConstants.getMode() == Mode.REAL;
            boot = forThisRobot(real, real ? load(operatingFile()) : new Loaded(null, ""));
        }
        return boot;
    }

    /** Resolves the shipped typed values against a loaded file, for the fitted hardware. */
    public static Status forThisRobot(boolean real, Loaded loaded) {
        SwerveModule module = Resolved.shipped().selection().swerveModule();
        return resolveAll(real, SwerveConstants.MODULE_CONFIGS, loaded, family(Resolved.Swerve.driveMotor()),
            family(Resolved.Swerve.steerMotor()), module == null ? "" : module.name(),
            module == null ? null : module.expectedSteerInverted());
    }

    /** A finished run's file contents, for the fitted motors. */
    public static Stored storedForThisRobot(Map<Corner, Measured> measured, String measuredAt, String gitSha) {
        return new Stored(measuredAt, gitSha, Resolved.Swerve.driveMotor().name(),
            family(Resolved.Swerve.driveMotor()), Resolved.Swerve.steerMotor().name(),
            family(Resolved.Swerve.steerMotor()), measured);
    }

    /** The file on this robot ({@code /home/lvuser/calibration/swerve-offsets.json}). */
    public static Path operatingFile() {
        return file(Filesystem.getOperatingDirectory().toPath());
    }

    // ==================================================================
    // The gate
    // ==================================================================

    /**
     * Why the routine may not run now, or null when it may: a real robot,
     * no FMS, Test mode, disabled (the same FMS lockout as live tuning).
     */
    public static String gate(boolean real, boolean enabled, boolean fmsAttached, boolean testMode) {
        if (!real) {
            return "Swerve calibration runs only on a real robot.";
        }
        if (fmsAttached) {
            return "An FMS is attached, so swerve calibration is off.";
        }
        if (!testMode) {
            return "Swerve calibration runs only in Test mode. Select Test on the Driver Station and "
                + "leave the robot disabled.";
        }
        if (enabled) {
            return "Swerve calibration runs only while the robot is disabled.";
        }
        return null;
    }

    // ==================================================================
    // The arithmetic of each step
    // ==================================================================

    /** Wraps rotations to [-0.5, 0.5). */
    public static double wrap(double rotations) {
        double w = rotations - Math.floor(rotations + 0.5);
        return w == 0.0 ? 0.0 : w; // no -0.0 in a paste line
    }

    /**
     * The offset that makes a wheel pointed straight forward read 0: the
     * negated raw absolute position, wrapped. It is written into the encoder's
     * own offset, so it is applied in exactly one place.
     */
    public static double offsetFromRaw(double rawRotations) {
        return Double.isFinite(rawRotations) ? wrap(-rawRotations) : Double.NaN;
    }

    /**
     * The steer step. The wheel was turned by hand; the absolute encoder
     * (counterclockwise-positive) and the steer motor's own position (read with
     * its inversion off) both moved. Opposite directions mean the motor must be
     * inverted, which is the "motor and sensor must agree" rule that keeps the
     * steer loop stable. Null when either moved less than
     * {@link #MIN_TRAVEL_ROTATIONS} of a wheel turn.
     *
     * @param encoderDeltaRotations the absolute encoder's change (wrapped here)
     * @param motorDeltaWheelRotations the steer motor's change, in wheel rotations
     */
    public static Boolean steerInverted(double encoderDeltaRotations, double motorDeltaWheelRotations) {
        double enc = wrap(encoderDeltaRotations);
        if (!moved(enc) || !moved(motorDeltaWheelRotations)) {
            return null;
        }
        return Math.signum(enc) != Math.signum(motorDeltaWheelRotations);
    }

    /**
     * The drive step. The robot was pushed forward by hand; a drive motor whose
     * position (read with its inversion off) went down must be inverted. Null
     * when it moved less than {@link #MIN_TRAVEL_ROTATIONS} of a wheel turn.
     */
    public static Boolean driveInverted(double driveDeltaWheelRotations) {
        if (!moved(driveDeltaWheelRotations)) {
            return null;
        }
        return driveDeltaWheelRotations < 0.0;
    }

    /**
     * Why the steer step stores nothing for a module whose absolute encoder
     * counted down while the wheel was turned counterclockwise.
     */
    public static final String ENCODER_CLOCKWISE = "the absolute encoder counted down for a counterclockwise "
        + "turn; turn the wheel counterclockwise, seen from above, and run the routine again, and if it still "
        + "counts down, the encoder counts clockwise (is it mounted face down?), which would mirror every wheel "
        + "angle and is not supported yet";

    /**
     * True when the absolute encoder moved at least {@link #MIN_TRAVEL_ROTATIONS}
     * and went down over the steer step, in which the wheel is turned
     * counterclockwise seen from above. The template fixes the encoder's
     * direction as counterclockwise positive, so such an encoder (or a wheel
     * turned the wrong way) must not be calibrated.
     */
    public static boolean encoderCountedClockwise(double encoderDeltaRotations) {
        double enc = wrap(encoderDeltaRotations);
        return moved(enc) && enc < 0.0;
    }

    private static boolean moved(double rotations) {
        return Double.isFinite(rotations) && Math.abs(rotations) >= MIN_TRAVEL_ROTATIONS;
    }

    /**
     * The Java line for one module, to paste over the same line in {@code SwerveConstants},
     * which pins the measured values in source control. It names the motor family the
     * inversions were measured with.
     */
    public static String pasteLine(Corner corner, ModuleConfig ids, Measured m, String motorFamily) {
        return "public static final ModuleConfig " + corner.name() + " = new ModuleConfig("
            + ids.driveId() + ", " + ids.turnId() + ", " + ids.cancoderId() + ", " + fmt(m.offsetRotations()) + ", "
            + m.driveInverted() + ", " + m.turnInverted() + ", " + quote(motorFamily) + ");";
    }

    // ==================================================================
    // The routine
    // ==================================================================

    /**
     * The routine as a state machine, fed one reading per module each loop.
     * One "Next" button moves it on; "Cancel", or losing the gate, stops it
     * without storing anything. {@code Swerve} carries out the actions: on
     * {@link Action#ENTER} it puts every module in coast with its encoder
     * offset at 0 and both inversions off; on {@link Action#ABORT} and
     * {@link Action#FINISH} it puts back what the modules run with.
     */
    public static final class Routine {

        /** Where the routine is. */
        public enum Step { IDLE, POINT_FORWARD, TURN, STRAIGHTEN, PUSH }

        /** What the caller must do this loop. */
        public enum Action { NONE, ENTER, ABORT, FINISH }

        /**
         * One module's readings, all in rotations: the absolute encoder, the
         * steer motor's own position in wheel rotations, and the drive motor's
         * position in wheel rotations.
         */
        public record Reading(double absoluteRotations, double steerMotorWheelRotations, double driveWheelRotations) {}

        /** The modules measured in full, and why each other one was not. */
        public record Result(Map<Corner, Measured> measured, List<String> notMeasured) {}

        public static final String IDLE_PROMPT = "Swerve calibration: select Test mode, keep the robot disabled, "
            + "and press Next to start.";
        public static final String POINT_FORWARD_PROMPT = "Point all four wheels straight forward (bevel gears to "
            + "the robot's left), then press Next.";
        /** One wheel at a time, so an encoder wired to the wrong corner shows up. */
        public static String turnPrompt(Corner c) {
            return "Turn only the " + c.name() + " wheel by hand, about a quarter turn counterclockwise, seen from "
                + "above, then press Next.";
        }
        public static final String STRAIGHTEN_PROMPT = "Point all four wheels straight forward again, then press Next.";
        public static final String PUSH_PROMPT = "Push the robot forward (toward its front, the +X direction) about "
            + "0.3 m in a straight line, then press Next.";

        private Step step = Step.IDLE;
        private String prompt = IDLE_PROMPT;
        private final double[] offsets = new double[4];
        private final Boolean[] turnInverted = new Boolean[4];
        private final String[] turnProblem = new String[4];
        private Reading[] steerStart = new Reading[4];
        private Reading[] driveStart = new Reading[4];
        private Reading[] lastTurn = new Reading[4];
        private int turning = 0; // which corner the TURN step is at
        private Result result;

        public Step step() { return step; }

        public String prompt() { return prompt; }

        /** The last finished run's result, or null. */
        public Result result() { return result; }

        /**
         * One loop.
         *
         * @param gate the reason the routine may not run, or null ({@link SwerveCalibration#gate})
         * @param next the Next button was pressed this loop
         * @param cancel the Cancel button was pressed this loop
         * @param now this loop's reading for each module, in {@link Corner} order
         */
        public Action update(String gate, boolean next, boolean cancel, Reading[] now) {
            if (step == Step.IDLE) {
                if (!next) {
                    return Action.NONE;
                }
                if (gate != null) {
                    prompt = gate;
                    return Action.NONE;
                }
                result = null;
                step = Step.POINT_FORWARD;
                prompt = POINT_FORWARD_PROMPT;
                return Action.ENTER;
            }
            if (gate != null || cancel) {
                step = Step.IDLE;
                prompt = "Swerve calibration stopped: " + (gate != null ? gate : "canceled.")
                    + " Nothing was stored, and the modules are back as they were.";
                return Action.ABORT;
            }
            if (!next) {
                return Action.NONE;
            }
            switch (step) {
                case POINT_FORWARD:
                    for (int i = 0; i < 4; i++) {
                        // Rounded to what the file and the paste line hold, so
                        // this run and the next boot apply the same number.
                        // (Math.round of NaN is 0, so a missing reading stays NaN.)
                        double offset = offsetFromRaw(now[i].absoluteRotations());
                        offsets[i] = Double.isFinite(offset) ? wrap(Math.round(offset * 1e4) / 1e4) : Double.NaN;
                    }
                    steerStart = now.clone();
                    lastTurn = now.clone();
                    turning = 0;
                    step = Step.TURN;
                    prompt = turnPrompt(Corner.values()[turning]);
                    return Action.NONE;
                case TURN:
                    double encoderDelta = now[turning].absoluteRotations() - lastTurn[turning].absoluteRotations();
                    double motorDelta = now[turning].steerMotorWheelRotations()
                        - lastTurn[turning].steerMotorWheelRotations();
                    turnProblem[turning] = turnProblem(turning, lastTurn, now, encoderDelta, motorDelta);
                    turnInverted[turning] = turnProblem[turning] != null ? null
                        : steerInverted(encoderDelta, motorDelta);
                    lastTurn = now.clone();
                    turning++;
                    if (turning < 4) {
                        prompt = turnPrompt(Corner.values()[turning]);
                        return Action.NONE;
                    }
                    step = Step.STRAIGHTEN;
                    prompt = STRAIGHTEN_PROMPT;
                    return Action.NONE;
                case STRAIGHTEN:
                    driveStart = now.clone();
                    step = Step.PUSH;
                    prompt = PUSH_PROMPT;
                    return Action.NONE;
                case PUSH:
                default:
                    result = finish(now);
                    step = Step.IDLE;
                    prompt = "Swerve calibration finished: " + result.measured().size() + " of 4 modules measured"
                        + (result.notMeasured().isEmpty() ? "." : ". " + String.join(" ", result.notMeasured()));
                    return Action.FINISH;
            }
        }

        /** Why the turn of one wheel cannot be used, or null. */
        private static String turnProblem(int turned, Reading[] before, Reading[] now, double encoderDelta,
                double motorDelta) {
            for (Corner c : Corner.values()) {
                int i = c.ordinal();
                if (i == turned) {
                    continue;
                }
                if (!moved(wrap(encoderDelta))
                        && Math.abs(wrap(now[i].absoluteRotations() - before[i].absoluteRotations())) > OTHER_WHEEL) {
                    return "the encoder of " + c.name() + " moved instead; check the CANcoder IDs in SwerveConstants";
                }
                if (!moved(motorDelta) && Math.abs(now[i].steerMotorWheelRotations()
                        - before[i].steerMotorWheelRotations()) > OTHER_WHEEL) {
                    return "the steer motor of " + c.name() + " moved instead; check the steer motor IDs in "
                        + "SwerveConstants";
                }
            }
            // The encoder's direction is fixed in code (counterclockwise positive),
            // never measured; one that read a counterclockwise turn as clockwise
            // would mirror every module angle, so nothing is stored for it.
            if (encoderCountedClockwise(encoderDelta)) {
                return ENCODER_CLOCKWISE;
            }
            double enc = Math.abs(wrap(encoderDelta));
            if (moved(enc) && moved(motorDelta) && Math.abs(Math.abs(motorDelta) - enc) > MAX_TRAVEL_MISMATCH * enc) {
                return "the encoder turned " + fmt(enc) + " of a turn and the steer motor " + fmt(Math.abs(motorDelta))
                    + "; check TURN_GEAR_RATIO and SWERVE_MODULE";
            }
            return null;
        }

        /** Degrees between a wheel and the forward direction recorded in the first step. */
        private double degreesOffForward(int i, Reading reading) {
            return Math.abs(wrap(reading.absoluteRotations() - steerStart[i].absoluteRotations())) * 360.0;
        }

        private Result finish(Reading[] now) {
            Map<Corner, Measured> measured = new EnumMap<>(Corner.class);
            List<String> notMeasured = new ArrayList<>();
            for (Corner c : Corner.values()) {
                int i = c.ordinal();
                Boolean drive = driveInverted(now[i].driveWheelRotations() - driveStart[i].driveWheelRotations());
                List<String> why = new ArrayList<>();
                if (!Double.isFinite(offsets[i])) {
                    why.add("the encoder gave no reading");
                }
                if (turnProblem[i] != null) {
                    why.add(turnProblem[i]);
                } else if (turnInverted[i] == null) {
                    why.add("the steer step saw less than " + fmt(MIN_TRAVEL_ROTATIONS) + " of a turn");
                }
                double off = Math.max(degreesOffForward(i, driveStart[i]), degreesOffForward(i, now[i]));
                if (off > MAX_OFF_FORWARD_DEG) {
                    why.add("the wheel was " + Math.round(off) + " degrees away from the forward direction of the first "
                        + "step while the robot was pushed");
                }
                if (drive == null) {
                    why.add("the drive step saw less than " + fmt(MIN_TRAVEL_ROTATIONS) + " of a wheel turn");
                }
                if (why.isEmpty()) {
                    measured.put(c, new Measured(offsets[i], drive, turnInverted[i]));
                } else {
                    notMeasured.add(c.name() + " was not measured (" + String.join("; ", why)
                        + "), so nothing is stored for it.");
                }
            }
            return new Result(measured, notMeasured);
        }
    }

    // ==================================================================
    // The file
    // ==================================================================

    /** The file under an operating directory. */
    public static Path file(Path operatingDirectory) {
        return operatingDirectory.resolve(FILE_NAME);
    }

    /** Reads the file. A missing or unreadable file gives no calibration and says why. */
    public static Loaded load(Path file) {
        if (!Files.exists(file)) {
            return new Loaded(null, "No swerve calibration file at " + file + ".");
        }
        try {
            return new Loaded(parse(Files.readString(file, StandardCharsets.UTF_8)), "");
        } catch (Exception ex) {
            return new Loaded(null, "The swerve calibration file " + file + " could not be read (" + ex.getMessage()
                + "), so it is treated as missing.");
        }
    }

    /**
     * Writes the file, replacing any old one in one step.
     *
     * @return "" on success, else why it failed
     */
    public static String write(Path file, Stored stored) {
        try {
            Files.createDirectories(file.getParent());
            Path tmp = file.resolveSibling(file.getFileName() + ".tmp");
            Files.writeString(tmp, toJson(stored), StandardCharsets.UTF_8);
            Files.move(tmp, file, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
            return "";
        } catch (Exception ex) {
            return "Could not write " + file + " (" + ex.getMessage() + ").";
        }
    }

    /** The file's text. */
    public static String toJson(Stored s) {
        StringBuilder b = new StringBuilder();
        b.append("{\n");
        b.append("  \"format\": ").append(FORMAT).append(",\n");
        b.append("  \"measuredAt\": ").append(quote(s.measuredAt())).append(",\n");
        b.append("  \"gitSha\": ").append(quote(s.gitSha())).append(",\n");
        b.append("  \"driveMotor\": ").append(quote(s.driveMotor())).append(",\n");
        b.append("  \"driveFamily\": ").append(quote(s.driveFamily())).append(",\n");
        b.append("  \"steerMotor\": ").append(quote(s.steerMotor())).append(",\n");
        b.append("  \"steerFamily\": ").append(quote(s.steerFamily())).append(",\n");
        b.append("  \"modules\": {");
        boolean first = true;
        for (Corner c : Corner.values()) {
            Measured m = s.modules().get(c);
            if (m == null) {
                continue;
            }
            b.append(first ? "\n" : ",\n");
            first = false;
            b.append("    \"").append(c.name()).append("\": {\"offsetRotations\": ")
                .append(fmt(m.offsetRotations())).append(", \"driveInverted\": ").append(m.driveInverted())
                .append(", \"turnInverted\": ").append(m.turnInverted()).append("}");
        }
        b.append(first ? "}\n" : "\n  }\n");
        b.append("}\n");
        return b.toString();
    }

    /**
     * Parses the file. Anything unexpected throws, and the caller treats the
     * file as missing: a half-understood calibration is worse than none.
     */
    public static Stored parse(String text) {
        Object root = new Json(text).document();
        Map<String, Object> o = object(root, "the file");
        Object format = o.get("format");
        if (!(format instanceof Double f) || f != FORMAT) {
            throw new IllegalArgumentException("format is " + format + ", expected " + FORMAT);
        }
        Map<String, Object> mods = object(o.get("modules"), "modules");
        Map<Corner, Measured> modules = new EnumMap<>(Corner.class);
        for (Map.Entry<String, Object> e : mods.entrySet()) {
            Corner c;
            try {
                c = Corner.valueOf(e.getKey());
            } catch (IllegalArgumentException ex) {
                throw new IllegalArgumentException("unknown module " + e.getKey());
            }
            Map<String, Object> m = object(e.getValue(), e.getKey());
            Object offset = m.get("offsetRotations");
            if (!(offset instanceof Double d) || !Double.isFinite(d) || d < -0.5 || d >= 0.5) {
                throw new IllegalArgumentException(e.getKey() + " offsetRotations is " + offset);
            }
            modules.put(c, new Measured((Double) offset, bool(m.get("driveInverted"), e.getKey() + " driveInverted"),
                bool(m.get("turnInverted"), e.getKey() + " turnInverted")));
        }
        return new Stored(string(o.get("measuredAt"), "measuredAt", false), string(o.get("gitSha"), "gitSha", false),
            string(o.get("driveMotor"), "driveMotor", false), string(o.get("driveFamily"), "driveFamily", true),
            string(o.get("steerMotor"), "steerMotor", false), string(o.get("steerFamily"), "steerFamily", true),
            modules);
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> object(Object v, String what) {
        if (!(v instanceof Map)) {
            throw new IllegalArgumentException(what + " is not an object");
        }
        return (Map<String, Object>) v;
    }

    private static boolean bool(Object v, String what) {
        if (!(v instanceof Boolean b)) {
            throw new IllegalArgumentException(what + " is " + v);
        }
        return b;
    }

    private static String string(Object v, String what, boolean required) {
        if (v == null && !required) {
            return "";
        }
        if (!(v instanceof String s) || (required && s.isEmpty())) {
            throw new IllegalArgumentException(what + " is " + v);
        }
        return s;
    }

    private static String quote(String s) {
        StringBuilder b = new StringBuilder("\"");
        for (char ch : (s == null ? "" : s).toCharArray()) {
            if (ch == '"' || ch == '\\') {
                b.append('\\').append(ch);
            } else if (ch < 0x20) {
                b.append(String.format(Locale.ROOT, "\\u%04x", (int) ch));
            } else {
                b.append(ch);
            }
        }
        return b.append('"').toString();
    }

    /** Four decimal places: a 4096-count encoder resolves 0.00024 of a turn. */
    static String fmt(double v) {
        String s = String.format(Locale.ROOT, "%.4f", v);
        return s.equals("-0.0000") ? "0.0000" : s;
    }

    private static String orList(List<String> items) {
        if (items.size() <= 1) {
            return items.isEmpty() ? "" : items.get(0);
        }
        if (items.size() == 2) {
            return items.get(0) + " or " + items.get(1);
        }
        return String.join(", ", items.subList(0, items.size() - 1)) + ", or " + items.get(items.size() - 1);
    }

    /** A small JSON reader: objects, arrays, strings, numbers, booleans, and null. */
    private static final class Json {
        private final String s;
        private int i;

        Json(String s) { this.s = s; }

        Object document() {
            Object v = value();
            ws();
            if (i != s.length()) {
                throw err("text after the end");
            }
            return v;
        }

        private Object value() {
            ws();
            if (i >= s.length()) {
                throw err("unexpected end");
            }
            char c = s.charAt(i);
            if (c == '{') {
                return obj();
            }
            if (c == '[') {
                return arr();
            }
            if (c == '"') {
                return str();
            }
            if (s.startsWith("true", i)) {
                i += 4;
                return Boolean.TRUE;
            }
            if (s.startsWith("false", i)) {
                i += 5;
                return Boolean.FALSE;
            }
            if (s.startsWith("null", i)) {
                i += 4;
                return null;
            }
            return num();
        }

        private Map<String, Object> obj() {
            Map<String, Object> out = new LinkedHashMap<>();
            i++;
            ws();
            if (peek('}')) {
                i++;
                return out;
            }
            while (true) {
                ws();
                if (!peek('"')) {
                    throw err("expected a key");
                }
                String k = str();
                ws();
                expect(':');
                if (out.put(k, value()) != null) {
                    throw err("duplicate key " + k);
                }
                ws();
                if (peek(',')) {
                    i++;
                } else {
                    expect('}');
                    return out;
                }
            }
        }

        private List<Object> arr() {
            List<Object> out = new ArrayList<>();
            i++;
            ws();
            if (peek(']')) {
                i++;
                return out;
            }
            while (true) {
                out.add(value());
                ws();
                if (peek(',')) {
                    i++;
                } else {
                    expect(']');
                    return out;
                }
            }
        }

        private String str() {
            StringBuilder b = new StringBuilder();
            i++;
            while (i < s.length()) {
                char c = s.charAt(i++);
                if (c == '"') {
                    return b.toString();
                }
                if (c == '\\') {
                    if (i >= s.length()) {
                        break;
                    }
                    char e = s.charAt(i++);
                    switch (e) {
                        case 'n': b.append('\n'); break;
                        case 't': b.append('\t'); break;
                        case 'r': b.append('\r'); break;
                        case 'b': b.append('\b'); break;
                        case 'f': b.append('\f'); break;
                        case 'u':
                            if (i + 4 > s.length()) {
                                throw err("bad escape");
                            }
                            b.append((char) Integer.parseInt(s.substring(i, i + 4), 16));
                            i += 4;
                            break;
                        default: b.append(e);
                    }
                } else {
                    b.append(c);
                }
            }
            throw err("unterminated string");
        }

        private Double num() {
            int start = i;
            while (i < s.length() && "+-0123456789.eE".indexOf(s.charAt(i)) >= 0) {
                i++;
            }
            if (start == i) {
                throw err("unexpected '" + s.charAt(i) + "'");
            }
            try {
                return Double.parseDouble(s.substring(start, i));
            } catch (NumberFormatException ex) {
                throw err("bad number");
            }
        }

        private void ws() {
            while (i < s.length() && Character.isWhitespace(s.charAt(i))) {
                i++;
            }
        }

        private boolean peek(char c) { return i < s.length() && s.charAt(i) == c; }

        private void expect(char c) {
            if (!peek(c)) {
                throw err("expected '" + c + "'");
            }
            i++;
        }

        private IllegalArgumentException err(String what) {
            return new IllegalArgumentException(what + " at character " + i);
        }
    }
}
