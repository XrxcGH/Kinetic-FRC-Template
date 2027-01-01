package frc.robot.util;

import com.ctre.phoenix6.hardware.ParentDevice;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotBase;

import frc.robot.hardware.Motor;

/**
 * Small Phoenix 6 helpers. The most useful is {@link #tryUntilOk}: applying a
 * device config can transiently fail on a busy CAN bus at boot, so retry a few
 * times instead of silently leaving a device unconfigured.
 *
 * Usage in an IO constructor:
 * <pre>
 *   PhoenixUtil.tryUntilOk(5, "Arm motor", () -> motor.getConfigurator().apply(config));
 * </pre>
 */
public final class PhoenixUtil {
    private PhoenixUtil() {}

    /** Held so the license alerts stay raised for the whole run. */
    private static final List<Alert> LICENSE_ALERTS = new ArrayList<>();

    /** The same, and raises a lasting alert that names {@code device} when it never worked. */
    public static boolean tryUntilOk(int maxAttempts, String device, Supplier<StatusCode> command) {
        boolean ok = tryUntilOk(maxAttempts, command);
        if (!ok) {
            ConfigProblems.report(device);
        }
        return ok;
    }

    /** Runs {@code command} until it returns an OK StatusCode or attempts run out. False means it never worked. */
    public static boolean tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
        long began = System.nanoTime();
        for (int i = 0; i < maxAttempts; i++) {
            StatusCode answer = command.get();
            if (answer.isOK()) {
                return true;
            }
            // On a slow computer the simulated bus comes up later than five tries take. Those tries do not count.
            if (answer == StatusCode.TxFailed && RobotBase.isSimulation() && System.nanoTime() - began < 5_000_000_000L) {
                i--;
            }
        }
        System.err.println("[PhoenixUtil] config did not apply cleanly after " + maxAttempts + " attempts");
        return false;
    }

    /** True once after a device lost power and came back. It then forgot its position. */
    public static boolean restarted(ParentDevice device) {
        return RobotBase.isReal() && device.hasResetOccurred();
    }

    /**
     * True when the device reports a Phoenix Pro license. Waits up to a quarter
     * second for the answer, so call it once, at construction.
     */
    public static boolean isProLicensed(TalonFX device) {
        var licensed = device.getIsProLicensed();
        licensed.waitForUpdate(0.25);
        return licensed.getStatus().isOK() && Boolean.TRUE.equals(licensed.getValue());
    }

    /**
     * The runtime half of {@code Constants.Hardware.PHOENIX_PRO}. The typed flag
     * decides whether the TalonFX requests ask for FOC (and which motor curve
     * the derived values use), so a log replays the same numbers. On a real
     * robot this checks the flag against what the devices report, and warns on
     * the console and with a MEDIUM alert when a device that is asked for FOC
     * has no Pro license: an unlicensed device refuses the FOC request. Nothing
     * is changed here; the fix is to license the device or set PHOENIX_PRO to
     * false. A no-op when FOC is not requested, and in simulation.
     *
     * @param foc     whether the mechanism's requests ask for FOC
     * @param what    the mechanism, for the message
     * @param devices the mechanism's TalonFXs
     */
    public static void warnIfUnlicensed(boolean foc, String what, TalonFX... devices) {
        if (!foc || RobotBase.isSimulation()) {
            return;
        }
        for (TalonFX device : devices) {
            if (!isProLicensed(device)) {
                licenseAlert("PHOENIX_PRO is true but " + what + " TalonFX " + device.getDeviceID()
                    + " reports no Pro license; it will refuse the FOC requests. License it or set "
                    + "Constants.Hardware.PHOENIX_PRO to false.");
            }
        }
    }

    /**
     * Tells a simulated TalonFX which motor it drives. It takes a Kraken X60 otherwise, works out a wrong current for
     * the faster X44, and its current limit then keeps the motor running. A real TalonFX does not need this.
     */
    public static void setSimMotor(Motor motor, TalonFX... devices) {
        if (RobotBase.isSimulation() && motor == Motor.KRAKEN_X44) {
            for (TalonFX device : devices) {
                device.getSimState().setMotorType(MotorType.KrakenX44);
            }
        }
    }

    /** Prints {@code msg} and raises it as a warning alert that stays up. */
    public static void licenseAlert(String msg) {
        System.err.println("[PhoenixUtil] " + msg);
        Alert alert = new Alert("Hardware: " + msg, AlertType.kWarning);
        alert.set(true);
        LICENSE_ALERTS.add(alert);
    }
}
