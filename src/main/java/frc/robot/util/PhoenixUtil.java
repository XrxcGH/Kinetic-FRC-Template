package frc.robot.util;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusCode;

/**
 * Small Phoenix 6 helpers. The most useful is {@link #tryUntilOk}: applying a
 * device config can transiently fail on a busy CAN bus at boot, so retry a few
 * times instead of silently leaving a device unconfigured.
 *
 * Usage in an IO constructor:
 * <pre>
 *   PhoenixUtil.tryUntilOk(5, () -> motor.getConfigurator().apply(config));
 * </pre>
 */
public final class PhoenixUtil {
    private PhoenixUtil() {}

    /** Runs {@code command} until it returns an OK StatusCode or attempts run out. */
    public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
        for (int i = 0; i < maxAttempts; i++) {
            if (command.get().isOK()) {
                return;
            }
        }
        System.err.println("[PhoenixUtil] config did not apply cleanly after " + maxAttempts + " attempts");
    }
}
