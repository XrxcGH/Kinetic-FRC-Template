package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;

import frc.robot.Constants.Hardware;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.Derived;
import frc.robot.hardware.Resolved;

/**
 * Keeps {@code deploy/pathplanner/settings.json} - which PathPlanner reads AT
 * RUNTIME through {@code RobotConfig.fromGUISettings()} - agreeing with the Java
 * constants. Multiple real repos have shipped a {@code maxDriveSpeed} in the GUI
 * JSON that disagreed with the code; every path then accelerates to a speed the
 * feedforward model doesn't match, and nothing names the mismatch. This does.
 *
 * The current-limit and motor-type checks are here because of the README's
 * headline feature: flip {@link Hardware#DRIVE_MOTOR} to NEO and the robot's
 * real drive limit becomes the NEO default, but this JSON keeps describing a
 * Kraken at its old limit. PathPlanner sizes achievable
 * acceleration from those numbers, so it plans feedforwards the robot cannot
 * follow and the robot silently runs behind its own path - which looks exactly
 * like badly tuned path-following gains and wastes an afternoon.
 *
 * Everything asserted here is edited in the PathPlanner GUI's settings panel, not
 * by hand. When one of these fails, open PathPlanner and change the number there.
 */
class PathPlannerSettingsSyncTest {

    private static String settingsJson() throws Exception {
        return Files.readString(Path.of("src", "main", "deploy", "pathplanner", "settings.json"));
    }

    private static double jsonNumber(String json, String key) {
        Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*(-?[0-9.]+)").matcher(json);
        assertTrue(m.find(), "settings.json is missing \"" + key + "\"");
        return Double.parseDouble(m.group(1));
    }

    private static String jsonString(String json, String key) {
        Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*\"([^\"]*)\"").matcher(json);
        assertTrue(m.find(), "settings.json is missing \"" + key + "\"");
        return m.group(1);
    }

    @Test
    void settingsJsonAgreesWithSwerveConstants() throws Exception {
        String json = settingsJson();

        assertEquals(Resolved.Swerve.maxLinearSpeedMps(), jsonNumber(json, "maxDriveSpeed"), 1e-6,
            "settings.json maxDriveSpeed must equal SwerveConstants.MAX_LINEAR_SPEED_MPS (as resolved)"
                + " (PathPlanner builds its kinematic model from the JSON, the robot drives on the constant)");

        assertEquals(SwerveConstants.ROBOT_MASS_KG, jsonNumber(json, "robotMass"), 1e-6,
            "settings.json robotMass must equal SwerveConstants.ROBOT_MASS_KG");
        assertEquals(Resolved.Swerve.robotMoi(), jsonNumber(json, "robotMOI"), 1e-6,
            "settings.json robotMOI must equal SwerveConstants.ROBOT_MOI (as resolved)");
        assertEquals(SwerveConstants.WHEEL_COF, jsonNumber(json, "wheelCOF"), 1e-6,
            "settings.json wheelCOF must equal SwerveConstants.WHEEL_COF");
        assertEquals(SwerveConstants.BUMPER_WIDTH_METERS, jsonNumber(json, "robotWidth"), 1e-6,
            "settings.json robotWidth must equal SwerveConstants.BUMPER_WIDTH_METERS");
        assertEquals(SwerveConstants.BUMPER_LENGTH_METERS, jsonNumber(json, "robotLength"), 1e-6,
            "settings.json robotLength must equal SwerveConstants.BUMPER_LENGTH_METERS");
        assertEquals(Resolved.Swerve.wheelRadiusMeters(), jsonNumber(json, "driveWheelRadius"), 1e-6,
            "settings.json driveWheelRadius must equal half of SwerveConstants.WHEEL_DIAMETER_METERS (as resolved)");
        assertEquals(Resolved.Swerve.driveGearRatio(), jsonNumber(json, "driveGearing"), 1e-6,
            "settings.json driveGearing must equal SwerveConstants.DRIVE_GEAR_RATIO (as resolved)"
                + " (it converts motor torque into wheel force, so a wrong ratio scales every acceleration limit)");
    }

    /**
     * The frame geometry PathPlanner uses to turn a chassis speed into four
     * module speeds. If it disagrees with KINEMATICS the planner and the robot
     * are driving different robots, and the error shows up as a rotation that
     * never quite lands.
     */
    @Test
    void moduleGeometryAgreesWithSwerveConstants() throws Exception {
        String json = settingsJson();

        assertEquals(SwerveConstants.TRACK_WIDTH_METERS, jsonNumber(json, "robotTrackwidth"), 1e-6,
            "settings.json robotTrackwidth must equal SwerveConstants.TRACK_WIDTH_METERS");

        String[] keys = {"flModuleX", "flModuleY", "frModuleX", "frModuleY",
                         "blModuleX", "blModuleY", "brModuleX", "brModuleY"};
        for (int i = 0; i < SwerveConstants.MODULE_TRANSLATIONS.length; i++) {
            assertEquals(SwerveConstants.MODULE_TRANSLATIONS[i].getX(), jsonNumber(json, keys[i * 2]), 1e-6,
                "settings.json " + keys[i * 2] + " must equal SwerveConstants.MODULE_TRANSLATIONS[" + i + "].getX()");
            assertEquals(SwerveConstants.MODULE_TRANSLATIONS[i].getY(), jsonNumber(json, keys[i * 2 + 1]), 1e-6,
                "settings.json " + keys[i * 2 + 1] + " must equal SwerveConstants.MODULE_TRANSLATIONS[" + i + "].getY()");
        }
    }

    /**
     * The check that catches the one-constant motor switch. PathPlanner turns the
     * current limit into the maximum wheel force it believes is available, so a
     * stale limit is not a cosmetic mismatch: it is every path in the project
     * planned for a robot that can accelerate harder than the real one.
     *
     * The motor name is the exact string PathPlanner's GUI writes for the
     * selected motor (frc.robot.hardware.Motor holds the GUI's names). A motor
     * the GUI has no name for (Kraken X44, NEO 2.0) is not checked: the GUI
     * cannot express it, and only its preview reads the field.
     */
    @Test
    void driveMotorAndCurrentLimitMatchTheSelectedDriveMotor() throws Exception {
        String json = settingsJson();
        String motorType = jsonString(json, "driveMotorType");
        double currentLimit = jsonNumber(json, "driveCurrentLimit");

        String expected = Hardware.DRIVE_MOTOR.pathPlannerName(
            Derived.usesFoc(Hardware.PHOENIX_PRO, Hardware.DRIVE_MOTOR));
        if (expected != null) {
            assertEquals(expected, motorType,
                "Hardware.DRIVE_MOTOR is " + Hardware.DRIVE_MOTOR + ", so settings.json driveMotorType must be \""
                    + expected + "\"; set it in the PathPlanner GUI");
        }
        assertEquals(Resolved.Swerve.driveCurrentLimit(), currentLimit, 1e-6,
            "settings.json driveCurrentLimit must equal SwerveConstants.DRIVE_CURRENT_LIMIT (as resolved for "
                + Hardware.DRIVE_MOTOR + "). PathPlanner sizes achievable acceleration from this number, and"
                + " planning against another motor's limit makes every path ask for acceleration the robot"
                + " cannot deliver");
    }
}
