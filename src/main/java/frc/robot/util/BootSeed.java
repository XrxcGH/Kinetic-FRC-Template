package frc.robot.util;

import java.util.HashSet;
import java.util.Set;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.StatusSignal;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;

/**
 * The one guard that stops a code redeploy from silently re-defining where a
 * mechanism is.
 *
 * A TalonFX (and a Spark MAX) keeps its encoder position when you redeploy code.
 * It only resets to zero when the motor controller loses power. But the flag a
 * subsystem uses to remember "I have already seeded this" is an ordinary field,
 * and that DOES reset every time new code starts. So an IO that seeds its
 * encoder unconditionally in its constructor will, on the third redeploy of the
 * afternoon, take whatever angle the arm happens to be parked at and call it
 * START_ANGLE. Soft limits, gravity compensation and the next stow are then all
 * computed from that lie, and the stow drives the arm through its hard stop at
 * full profile speed. From the driver station it looks like a mechanical fault.
 *
 * So each IO asks here first, and only seeds when the encoder still reads
 * essentially zero - true on a fresh power-up, false after a redeploy of a
 * mechanism that has moved.
 *
 * Skipping the seed is always the safe branch. The number the seed would write
 * is only correct if the mechanism has not moved since the last boot, and in
 * that case the encoder already holds it.
 *
 * @see frc.robot.Constants#REDEPLOY_DETECT_DEG
 */
public final class BootSeed {
    private BootSeed() {}

    private static final Set<String> NO_POSITION = new HashSet<>();

    private static final double FIRST_FRAME_TIMEOUT_SEC = 0.5;

    /** A TalonFX position that really came from the device (in the signal's rotations), or NaN. */
    public static double firstReading(StatusSignal<Angle> position) {
        position.waitForUpdate(FIRST_FRAME_TIMEOUT_SEC);
        return position.getStatus().isOK() ? position.getValueAsDouble() : Double.NaN;
    }

    /** A SPARK position that really came from the device (in the encoder's units), or NaN. */
    public static double firstReading(SparkBase motor, RelativeEncoder encoder) {
        if (RobotBase.isSimulation()) {
            return encoder.getPosition();
        }
        // REVLib has no "wait for a frame", but a SPARK that has sent nothing
        // reads a battery voltage of 0. Its frames all arrive within 50 ms.
        if (!answersWithin(FIRST_FRAME_TIMEOUT_SEC, motor::getBusVoltage)) {
            return Double.NaN;
        }
        Timer.delay(0.05);
        return encoder.getPosition();
    }

    /**
     * Waits until a SPARK sends its battery voltage. False when none came in time.
     *
     * <p>This needs getFPGATimestamp. AdvantageKit stops the clock of
     * {@code Timer.getTimestamp()} while the robot is being built, so a wait that looks
     * at that one never ends, and the robot code never starts.
     */
    static boolean answersWithin(double seconds, DoubleSupplier batteryVoltage) {
        double giveUp = Timer.getFPGATimestamp() + seconds;
        while (batteryVoltage.getAsDouble() < 4.0) {
            if (Timer.getFPGATimestamp() > giveUp) {
                return false;
            }
            Timer.delay(0.01);
        }
        return true;
    }

    /**
     * True when this mechanism's controller sent no position at startup. If it gets
     * power later it counts from 0 wherever it stands, so it must not move.
     */
    public static boolean gaveNoPosition(String mechanism) { return NO_POSITION.contains(mechanism); }

    /**
     * True when {@code reading} is close enough to zero that the controller has
     * clearly just powered up, so seeding the encoder is safe.
     *
     * <p>Prints on the SKIP path only, because that is the surprising one: a
     * team that redeploys with the arm raised should see a line saying the boot
     * seed was declined and why, rather than wondering later why the numbers
     * look right.
     *
     * <p>Pass it a {@code firstReading(...)}: read too early, a position is 0
     * before the device has sent anything, which looks like a fresh power-up.
     *
     * @param mechanism  name used in the console message, e.g. "Arm"
     * @param reading    the encoder position right now, in the mechanism's own
     *                   units (degrees, inches, rotations); NaN when the device
     *                   gave none, and then nothing is seeded
     * @param tolerance  how far from zero still counts as "has not moved", in
     *                   those same units
     * @param units      unit name for the console message, e.g. "deg"
     */
    public static boolean isFreshPowerCycle(String mechanism, double reading,
            double tolerance, String units) {
        if (Double.isNaN(reading)) {
            NO_POSITION.add(mechanism);
            DriverStation.reportError("[" + mechanism + "] Boot: the motor controller sent no position, so its zero "
                + "was not set, and it stays switched off. Check its power and CAN wiring, put it in its start position, "
                + "and turn the robot off and on.", false);
            return false;
        }
        if (Math.abs(reading) <= tolerance) {
            return true;
        }
        System.out.println("[" + mechanism + "] Boot: encoder already reads "
            + String.format("%.2f", reading) + " " + units
            + " - keeping it. This is a code redeploy, not a power cycle, so the"
            + " existing position is the better information.");
        return false;
    }
}
