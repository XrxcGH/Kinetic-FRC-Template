package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleMotor;

/**
 * Keeps {@code deploy/pathplanner/settings.json} - which PathPlanner reads AT
 * RUNTIME through {@code RobotConfig.fromGUISettings()} - agreeing with the Java
 * constants. Multiple real repos have shipped a {@code maxDriveSpeed} in the GUI
 * JSON that disagreed with the code; every path then accelerates to a speed the
 * feedforward model doesn't match, and nothing names the mismatch. This does.
 *
 * The current-limit and motor-type checks are here because of the README's
 * headline feature: flip {@link SwerveConstants#MODULE_MOTOR} to NEO and the
 * robot's real drive limit becomes {@code DRIVE_CURRENT_LIMIT_NEO}, but this
 * JSON keeps describing a Kraken at its old limit. PathPlanner sizes achievable
 * acceleration from those numbers, so it plans feedforwards the robot cannot
 * follow and the robot silently runs behind its own path - which looks exactly
 * like badly tuned path-following gains and wastes an afternoon.
 *
 * Everything asserted here is edited in the PathPlanner GUI's settings panel, not
 * by hand. When one of these fails, open PathPlanner and change the number there.
 */
class PathPlannerSettingsSyncTest {

    /** The string PathPlanner writes for a Kraken X60. Other motors spell it
     *  differently; the GUI is the authority on the exact text. */
    private static final String KRAKEN_MOTOR_TYPE = "krakenX60";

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

        assertEquals(SwerveConstants.MAX_LINEAR_SPEED_MPS, jsonNumber(json, "maxDriveSpeed"), 1e-6,
            "settings.json maxDriveSpeed must equal SwerveConstants.MAX_LINEAR_SPEED_MPS"
                + " (PathPlanner builds its kinematic model from the JSON, the robot drives on the constant)");

        assertTrue(jsonNumber(json, "robotMass") > 0, "robotMass must be positive - VERIFY against the real robot");
        assertTrue(jsonNumber(json, "robotMOI") > 0,
            "robotMOI must be positive - VERIFY (the shipped 6.883 is a placeholder, not a measurement)");
        assertEquals(SwerveConstants.WHEEL_RADIUS_METERS, jsonNumber(json, "driveWheelRadius"), 1e-6,
            "settings.json driveWheelRadius must equal SwerveConstants.WHEEL_RADIUS_METERS");
        assertEquals(SwerveConstants.DRIVE_GEAR_RATIO, jsonNumber(json, "driveGearing"), 1e-6,
            "settings.json driveGearing must equal SwerveConstants.DRIVE_GEAR_RATIO"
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
     * The NEO case only asserts that the motor type is no longer the Kraken
     * string, rather than guessing what PathPlanner calls a NEO - the GUI writes
     * the exact spelling, and a test that guesses it wrong is worse than one that
     * checks a little less.
     */
    @Test
    void driveMotorAndCurrentLimitMatchTheSelectedModuleMotor() throws Exception {
        String json = settingsJson();
        String motorType = jsonString(json, "driveMotorType");
        double currentLimit = jsonNumber(json, "driveCurrentLimit");

        if (SwerveConstants.MODULE_MOTOR == ModuleMotor.KRAKEN) {
            assertEquals(KRAKEN_MOTOR_TYPE, motorType,
                "SwerveConstants.MODULE_MOTOR is KRAKEN, so settings.json driveMotorType must be \""
                    + KRAKEN_MOTOR_TYPE + "\" - set it in the PathPlanner GUI");
            assertEquals(SwerveConstants.DRIVE_STATOR_CURRENT_LIMIT, currentLimit, 1e-6,
                "settings.json driveCurrentLimit must equal SwerveConstants.DRIVE_STATOR_CURRENT_LIMIT"
                    + " - PathPlanner sizes achievable acceleration from this number");
        } else {
            assertTrue(!KRAKEN_MOTOR_TYPE.equals(motorType),
                "SwerveConstants.MODULE_MOTOR is NEO but settings.json still says driveMotorType \""
                    + KRAKEN_MOTOR_TYPE + "\" - pick the NEO in the PathPlanner GUI's settings panel");
            assertEquals(SwerveConstants.DRIVE_CURRENT_LIMIT_NEO, currentLimit, 1e-6,
                "settings.json driveCurrentLimit must equal SwerveConstants.DRIVE_CURRENT_LIMIT_NEO"
                    + " - a NEO's real limit is far below the Kraken figure, and planning against the"
                    + " Kraken number makes every path ask for acceleration the robot cannot deliver");
        }
    }
}
