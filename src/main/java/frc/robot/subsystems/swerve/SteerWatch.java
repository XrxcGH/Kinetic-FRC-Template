package frc.robot.subsystems.swerve;

import edu.wpi.first.math.MathUtil;

/**
 * Watches whether the steer SPARK of a module still knows its wheel's angle.
 *
 * <p>A SPARK that loses power for a moment counts from 0 again. The CANcoder still knows the
 * angle, so the SPARK can be told. Until the angle has arrived, the module gets no power: a
 * wheel that points another way than the code thinks would push the robot sideways.
 *
 * <p>There is no hardware in this class, so a test can play every order of events.
 */
final class SteerWatch {

    private static final double AGREE_RAD = Math.toRadians(5.0);
    // This far beside the CANcoder is more than the delay between the two sensors.
    private static final double FAR_APART_RAD = Math.toRadians(30.0);
    private static final double NEAR_ZERO_RAD = Math.toRadians(10.0);

    private boolean lost = false;
    private boolean sent = false;
    private double lastMotorRad = Double.NaN;

    /**
     * Call once per loop.
     *
     * @param restarted     true in the loop in which the SPARK reports a restart
     * @param absoluteKnown whether the CANcoder answers
     * @param absoluteRad   the wheel's angle from the CANcoder
     * @param motorRad      the wheel's angle from the SPARK
     * @return true when the SPARK must be told the CANcoder's angle now
     */
    boolean update(boolean restarted, boolean absoluteKnown, double absoluteRad, double motorRad) {
        double apart = Math.abs(MathUtil.angleModulus(absoluteRad - motorRad));
        // The report can come later than the wrong angle. A reading that falls to 0 while the
        // wheel stands somewhere else is enough.
        boolean fellToZero = absoluteKnown && apart > FAR_APART_RAD
            && Math.abs(motorRad) < NEAR_ZERO_RAD && Math.abs(motorRad - lastMotorRad) > FAR_APART_RAD;
        lastMotorRad = motorRad;
        if (restarted || !lost && fellToZero) {
            lost = true;
            sent = false;
        }
        if (!lost || !absoluteKnown) {
            return false;
        }
        // 0 is also what it says right after a restart, so only an answer to our message counts.
        if (sent && apart <= AGREE_RAD) {
            lost = false;
            return false;
        }
        return true;
    }

    /** Whether the angle could be sent. */
    void sent(boolean ok) { sent = ok; }

    /** True while the SPARK does not know the wheel's angle: the module must get no power. */
    boolean isLost() { return lost; }
}
