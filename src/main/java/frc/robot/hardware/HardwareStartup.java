package frc.robot.hardware;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

import frc.robot.hardware.HardwareValidation.Problem;
import frc.robot.hardware.HardwareValidation.Result;

/**
 * The two calls {@code Robot} makes at boot for the hardware selection in
 * {@code Constants.Hardware}.
 *
 * <ol>
 *   <li>{@link #recordMetadata()}: every selection and every resolved value,
 *       with where it came from ("5.357 derived (SDS_MK4I L3_PLUS)", "0.102
 *       typed; datasheet seed 0.1023 (...), information only"), recorded as log
 *       metadata so a log names the hardware and the numbers that produced
 *       it.</li>
 *   <li>{@link #check(boolean)}: the selection is checked before anything is
 *       built, by {@link HardwareValidation} and by
 *       {@link BackendChoice#notBuiltYet} (a backend this branch has no IO for
 *       yet). Errors throw with the full list, so the robot code does not start
 *       and the Driver Station shows every problem at once. Warnings are printed
 *       and raised as warning alerts. Notes (a value that came from a default the
 *       team should know about) are printed.</li>
 * </ol>
 */
public final class HardwareStartup {

    /** Console prefix for every line this class prints. */
    public static final String PREFIX = "[Hardware] ";

    /** Held so the alerts stay raised for the whole run. */
    private static final List<Alert> ALERTS = new ArrayList<>();

    private HardwareStartup() {}

    /** Records the selection and every resolved value as log metadata. Call before {@code Logger.start()}. */
    public static void recordMetadata() {
        Resolved.shipped().metadata().forEach(Logger::recordMetadata);
    }

    /**
     * Checks the shipped selection, prints every resolved value and every
     * problem, raises an alert per warning, and throws if there is any error.
     *
     * @param real true on a real robot, where simulation-only choices are errors
     * @return the result, when it has no errors
     */
    public static Result check(boolean real) {
        HardwareSelection sel = Resolved.shipped().selection();
        List<Problem> problems = new ArrayList<>(
            HardwareValidation.check(sel, LiveRanges.of(Resolved.shipped()), real).problems());
        problems.addAll(BackendChoice.notBuiltYet(sel));
        Result r = new Result(problems);
        for (String line : Resolved.shipped().report()) {
            System.out.println(PREFIX + line);
        }
        for (Problem p : r.notes()) {
            System.out.println(PREFIX + "NOTE: " + p.message());
        }
        for (Problem p : r.warnings()) {
            System.out.println(PREFIX + "WARNING: " + p.message());
            Alert alert = new Alert("Hardware: " + p.message(), AlertType.kWarning);
            alert.set(true);
            ALERTS.add(alert);
        }
        r.throwIfErrors();
        return r;
    }
}
