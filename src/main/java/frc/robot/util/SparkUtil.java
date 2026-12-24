package frc.robot.util;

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
 *   SparkUtil.tryUntilOk(5, () -> motor.configure(config, resetMode, persistMode));
 * </pre>
 */
public final class SparkUtil {
    private SparkUtil() {}

    /** True after a SPARK lost power and came back. It then forgot its position. */
    public static boolean restarted(SparkBase motor) {
        if (RobotBase.isReal() && motor.getStickyWarnings().hasReset) {
            motor.clearFaults(); // the flag stays up until somebody clears it
            return true;
        }
        return false;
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
