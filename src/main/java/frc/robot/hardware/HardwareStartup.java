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

    /**
     * Records the selection, every resolved value, and the swerve calibration
     * the robot booted with (each module's offset and inversions and where they
     * came from) as log metadata. Call before {@code Logger.start()}.
     */
    public static void recordMetadata() {
        Resolved.shipped().metadata().forEach(Logger::recordMetadata);
        SwerveCalibration.boot().metadata().forEach(Logger::recordMetadata);
    }

    /**
     * Checks the shipped selection, prints every resolved value and every
     * problem, raises an alert per warning, and throws if there is any error.
     *
     * @param real true on a real robot, where simulation-only choices are errors
     * @return the result, when it has no errors
     */
    public static Result check(boolean real) { return check(Resolved.shipped(), real); }

    /** The same for any robot, so that a test can give it a wrong one. */
    static Result check(Resolved robot, boolean real) {
        HardwareSelection sel = robot.selection();
        List<Problem> problems = new ArrayList<>(
            HardwareValidation.check(sel, LiveRanges.of(robot), real).problems());
        problems.addAll(BackendChoice.notBuiltYet(sel));
        Result r = new Result(problems);
        for (String line : robot.report()) {
            System.out.println(PREFIX + line);
        }
        // Not an error: the robot code starts, and Swerve refuses the modules
        // that are missing a value until they are measured (HIGH alert).
        SwerveCalibration.Status calibration = SwerveCalibration.boot();
        for (String line : calibration.report()) {
            System.out.println(PREFIX + line);
        }
        if (calibration.refusesAny()) {
            System.out.println(PREFIX + "WARNING: " + calibration.refusal());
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
