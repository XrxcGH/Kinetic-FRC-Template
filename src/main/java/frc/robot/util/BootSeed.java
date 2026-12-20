package frc.robot.util;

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

    /**
     * True when {@code reading} is close enough to zero that the controller has
     * clearly just powered up, so seeding the encoder is safe.
     *
     * <p>Prints on the SKIP path only, because that is the surprising one: a
     * team that redeploys with the arm raised should see a line saying the boot
     * seed was declined and why, rather than wondering later why the numbers
     * look right.
     *
     * <p>Known limit: on a real robot the first read of a status signal can
     * return 0 before the device has sent its first CAN frame, in which case
     * this says "fresh power-up" and the IO seeds. That is exactly what an
     * unguarded seed did anyway, so nothing is worse than before - but if you
     * want certainty, block briefly for the first frame
     * ({@code signal.waitForUpdate(0.25)}) before calling this.
     *
     * @param mechanism  name used in the console message, e.g. "Arm"
     * @param reading    the encoder position right now, in the mechanism's own
     *                   units (degrees, inches, rotations)
     * @param tolerance  how far from zero still counts as "has not moved", in
     *                   those same units
     * @param units      unit name for the console message, e.g. "deg"
     */
    public static boolean isFreshPowerCycle(String mechanism, double reading,
            double tolerance, String units) {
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
