package frc.robot.subsystems;

/**
 * What the robot has to do with every mechanism, whatever it is.
 *
 * <p>{@code RobotContainer} has one list of them. From that list come the call of
 * {@link #periodic()}, the stop when the robot is disabled, "enabling moves nothing", the
 * alerts for a motor that is silent or that forgot its position, and {@code Driver/Ready}. So
 * a mechanism that is in the list cannot be forgotten in one of these places, and the
 * compiler asks for every method here.
 */
public interface Mechanism {

    /** The name in alerts, for example "Elevator". */
    String getName();

    /** Reads the inputs and commands the motors. Once per loop. */
    void periodic();

    /** No power, until somebody asks for something again. */
    void stop();

    /** Stay exactly where it is now, held against gravity. What only spins stops. */
    void holdStill();

    /** True while every motor answers. */
    boolean isConnected();

    /** True after a motor controller restarted and forgot the position. False for what only spins. */
    boolean isZeroLost();

    /**
     * False while it sticks out and HOLD or IDLE would stow it. The drive team gets a warning
     * then. True for a mechanism that no state stows, or that cannot tip the robot.
     */
    boolean isNearStowed();
}
