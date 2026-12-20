package frc.robot.hardware;

import java.math.BigDecimal;
import java.math.MathContext;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import frc.robot.Constants.SwerveConstants;

/**
 * Writes the derived fields of {@code deploy/pathplanner/settings.json} from the
 * resolved hardware, so a motor or module swap in {@code Constants} is a
 * one-file edit (design 2.4.1). The Gradle task {@code syncPathPlannerSettings}
 * runs it before {@code test} and before every deploy.
 *
 * <p>Only the derived keys change: {@code maxDriveSpeed}, {@code driveWheelRadius},
 * {@code driveGearing}, {@code driveMotorType}, {@code driveCurrentLimit},
 * {@code robotTrackwidth}, the eight module X and Y fields, {@code robotMass},
 * {@code robotMOI}, {@code wheelCOF}, {@code robotWidth}, and
 * {@code robotLength}. Each value is replaced in place, so the GUI's own keys,
 * the key order, and the formatting stay as the GUI wrote them. The file is
 * written only when a value changed.
 *
 * <p>The robot does not read this file: it builds PathPlanner's
 * {@code RobotConfig} in code from the same values
 * ({@code Swerve.pathPlannerConfig()}). The GUI reads it for its previews.
 */
public final class PathPlannerSettingsWriter {

    private PathPlannerSettingsWriter() {}

    /** What a rewrite produced: the new text, the keys it changed, and anything it left alone and why. */
    public record Result(String json, List<String> changed, List<String> warnings) {}

    /**
     * The derived fields for a resolved robot, in the order the GUI writes
     * them. A String value is the {@code driveMotorType}; null means the
     * motor has no PathPlanner GUI name.
     */
    public static Map<String, Object> fields(Resolved r, double wheelCof) {
        HardwareSelection.SwerveInputs in = r.selection().swerve();
        Resolved.SwerveValues sw = r.swerve();
        double x = in.wheelBaseMeters() / 2.0;
        double y = in.trackWidthMeters() / 2.0;
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("robotWidth", in.bumperWidthMeters());
        out.put("robotLength", in.bumperLengthMeters());
        out.put("robotMass", in.robotMassKg());
        out.put("robotMOI", sw.robotMoi().value());
        out.put("robotTrackwidth", in.trackWidthMeters());
        out.put("driveWheelRadius", sw.wheelRadiusMeters());
        out.put("driveGearing", sw.driveGearRatio().value());
        out.put("maxDriveSpeed", sw.maxLinearSpeedMps().value());
        Motor drive = sw.driveMotor();
        out.put("driveMotorType", drive == null || drive.isAuto() ? null : drive.pathPlannerName(sw.driveFoc()));
        out.put("driveCurrentLimit", sw.driveCurrentLimit().value());
        out.put("wheelCOF", wheelCof);
        out.put("flModuleX", x);
        out.put("flModuleY", y);
        out.put("frModuleX", x);
        out.put("frModuleY", -y);
        out.put("blModuleX", -x);
        out.put("blModuleY", y);
        out.put("brModuleX", -x);
        out.put("brModuleY", -y);
        return out;
    }

    /** The fields for the shipped Constants. */
    public static Map<String, Object> shippedFields() {
        return fields(Resolved.shipped(), SwerveConstants.WHEEL_COF);
    }

    /**
     * Replaces each field's value in {@code json}, leaving every other byte as
     * it was. A key the file does not have is reported, not added, so the
     * file's layout stays the GUI's.
     */
    public static Result rewrite(String json, Map<String, Object> fields, String driveMotorName) {
        String out = json;
        List<String> changed = new ArrayList<>();
        List<String> warnings = new ArrayList<>();
        for (Map.Entry<String, Object> e : fields.entrySet()) {
            String key = e.getKey();
            Object value = e.getValue();
            Matcher m = Pattern.compile("(\"" + Pattern.quote(key) + "\"\\s*:\\s*)(\"[^\"]*\"|-?[0-9][0-9.eE+-]*)")
                .matcher(out);
            if (!m.find()) {
                warnings.add("settings.json has no \"" + key + "\"; open the project once in the PathPlanner GUI "
                    + "so it writes the full settings file.");
                continue;
            }
            String old = m.group(2);
            String replacement;
            if (key.equals("driveMotorType")) {
                if (value == null) {
                    warnings.add(driveMotorName + " has no driveMotorType in the PathPlanner GUI; settings.json "
                        + "keeps its old motor. The robot uses the in-code RobotConfig, so only the GUI preview "
                        + "is affected.");
                    continue;
                }
                replacement = "\"" + value + "\"";
                if (old.equals(replacement)) {
                    continue;
                }
            } else {
                double v = (Double) value;
                if (!Double.isFinite(v)) {
                    warnings.add(key + " is not resolved (the boot check names the field to set); settings.json "
                        + "keeps " + old + ".");
                    continue;
                }
                if (!old.startsWith("\"") && same(Double.parseDouble(old), v)) {
                    continue;
                }
                replacement = format(v);
            }
            out = out.substring(0, m.start(2)) + replacement + out.substring(m.end(2));
            changed.add(key + ": " + old + " -> " + replacement);
        }
        return new Result(out, changed, warnings);
    }

    /** Equal to within the 12 figures {@link #format} keeps, so a second run writes nothing. */
    private static boolean same(double a, double b) {
        return Math.abs(a - b) <= 1e-9 * Math.max(1.0, Math.abs(b));
    }

    /** Twelve significant figures, written the way the GUI writes a number (68.0, 0.314325). */
    static String format(double v) {
        String s = new BigDecimal(v).round(new MathContext(12)).stripTrailingZeros().toPlainString();
        return s.contains(".") ? s : s + ".0";
    }

    /** {@code args[0]}: the settings.json path. */
    public static void main(String[] args) throws Exception {
        Path path = Path.of(args.length > 0 ? args[0] : "src/main/deploy/pathplanner/settings.json");
        if (!Files.exists(path)) {
            System.out.println("[syncPathPlannerSettings] " + path + " does not exist; nothing to write. "
                + "The robot builds its PathPlanner config in code and does not need it.");
            return;
        }
        String json = Files.readString(path, StandardCharsets.UTF_8);
        Result r = rewrite(json, shippedFields(), String.valueOf(Resolved.shipped().swerve().driveMotor()));
        for (String w : r.warnings()) {
            System.out.println("[syncPathPlannerSettings] WARNING: " + w);
        }
        if (r.changed().isEmpty()) {
            System.out.println("[syncPathPlannerSettings] settings.json is up to date.");
            return;
        }
        Files.writeString(path, r.json(), StandardCharsets.UTF_8);
        for (String c : r.changed()) {
            System.out.println("[syncPathPlannerSettings] " + c);
        }
    }
}
