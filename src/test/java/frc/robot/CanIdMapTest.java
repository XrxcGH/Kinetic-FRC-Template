package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.Constants.VisionConstants;

/**
 * Validates the CAN ID map by REFLECTION over every {@code *_ID} constant in
 * {@link Constants} (plus the per-module swerve IDs), so a team filling in the
 * ADD markers cannot ship a duplicate or out-of-range ID with no message naming
 * the field. Phoenix device IDs stop at 62 - a real robot has crashed on boot
 * from an ID of 64, and simulated CAN allocation fails soft, so only this test
 * catches it before the field does.
 */
class CanIdMapTest {

    private static final int MIN_ID = 0;
    private static final int MAX_ID = 62; // Phoenix devices: 0-62

    @Test
    void canIdsAreUniqueAndInRange() throws Exception {
        Map<Integer, String> owners = new HashMap<>();
        List<String> problems = new ArrayList<>();

        for (Class<?> nested : Constants.class.getDeclaredClasses()) {
            for (Field field : nested.getDeclaredFields()) {
                if (Modifier.isStatic(field.getModifiers())
                        && field.getType() == int.class
                        && field.getName().endsWith("_ID")) {
                    field.setAccessible(true);
                    register(owners, problems, nested.getSimpleName() + "." + field.getName(),
                        field.getInt(null));
                }
            }
        }
        for (int i = 0; i < SwerveConstants.MODULE_CONFIGS.length; i++) {
            ModuleConfig cfg = SwerveConstants.MODULE_CONFIGS[i];
            register(owners, problems, "SwerveConstants.MODULE_CONFIGS[" + i + "].driveId", cfg.driveId());
            register(owners, problems, "SwerveConstants.MODULE_CONFIGS[" + i + "].turnId", cfg.turnId());
            register(owners, problems, "SwerveConstants.MODULE_CONFIGS[" + i + "].cancoderId", cfg.cancoderId());
        }

        // Floor = the irreducible swerve core (4 modules x 3 devices + Pigeon).
        // Deliberately low so the documented delete-a-mechanism workflow does not
        // break this test; it only guards against reflection silently finding nothing.
        assertTrue(owners.size() >= 13, "expected to discover the CAN map, found only " + owners.size());
        assertTrue(problems.isEmpty(), "CAN ID problems:\n" + String.join("\n", problems));
    }

    /** Adding a Limelight name without a matching mounting row must fail HERE,
     *  not as a boot error on the robot. */
    @Test
    void limelightCameraArraysArePaired() {
        assertTrue(VisionConstants.LIMELIGHT_NAMES.length == VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA.length,
            "LIMELIGHT_NAMES (" + VisionConstants.LIMELIGHT_NAMES.length
                + ") and LIMELIGHT_ROBOT_TO_CAMERA (" + VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA.length
                + ") must be paired 1:1");
        for (double[] mounting : VisionConstants.LIMELIGHT_ROBOT_TO_CAMERA) {
            assertTrue(mounting.length == 6, "each mounting row is {fwd, right, up, roll, pitch, yaw}");
        }
    }

    private static void register(Map<Integer, String> owners, List<String> problems, String name, int id) {
        if (id < MIN_ID || id > MAX_ID) {
            problems.add(name + " = " + id + " is outside the Phoenix range " + MIN_ID + "-" + MAX_ID);
        }
        String previous = owners.putIfAbsent(id, name);
        if (previous != null) {
            problems.add(name + " and " + previous + " both use CAN ID " + id);
        }
    }
}
