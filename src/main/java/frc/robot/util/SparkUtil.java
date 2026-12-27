package frc.robot.util;

import java.util.IdentityHashMap;
import java.util.Map;
import java.util.function.Supplier;

import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * Small REVLib helpers - the Spark twin of {@link PhoenixUtil}. Applying a
 * config can transiently fail on a busy CAN bus at boot, so retry a few times
 * instead of silently leaving a device unconfigured.
 *
 * Usage in an IO constructor:
 * <pre>
 *   SparkUtil.tryUntilOk(5, "Arm motor", () -> motor.configure(config, resetMode, persistMode));
 * </pre>
 */
public final class SparkUtil {
    private SparkUtil() {}

    /**
     * How often a SPARK that counts a position reports a restart. REV's normal 250 ms would
     * let the robot use the wrong position for that long.
     */
    public static final int RESTART_REPORT_MS = 20;

    private static final Map<SparkBase, RestartFlag> FLAGS = new IdentityHashMap<>();

    /** True once after a SPARK lost power and came back. It then forgot its position. Call it every loop. */
    public static boolean restarted(SparkBase motor) {
        if (!RobotBase.isReal()) {
            return false;
        }
        boolean up = motor.getStickyWarnings().hasReset;
        if (up) {
            motor.clearFaults(); // it stays up until somebody clears it, and that takes a few loops
        }
        return FLAGS.computeIfAbsent(motor, m -> new RestartFlag()).goesUp(up);
    }

    /** The same, and raises a lasting alert that names {@code device} when it never worked. */
    public static boolean tryUntilOk(int maxAttempts, String device, Supplier<REVLibError> command) {
        boolean ok = tryUntilOk(maxAttempts, command);
        if (!ok) {
            ConfigProblems.report(device);
        }
        return ok;
    }

    /** Runs {@code command} until it returns kOk or attempts run out. False means it never worked. */
    public static boolean tryUntilOk(int maxAttempts, Supplier<REVLibError> command) {
        for (int i = 0; i < maxAttempts; i++) {
            if (command.get() == REVLibError.kOk) {
                return true;
            }
        }
        System.err.println("[SparkUtil] config did not apply cleanly after " + maxAttempts + " attempts");
        return false;
    }
}
