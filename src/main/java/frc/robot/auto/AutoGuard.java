package frc.robot.auto;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WrapperCommand;

/**
 * Runs an autonomous routine and ends it, instead of the whole robot program,
 * when something goes wrong.
 *
 * <p>Two things end the routine early:
 * <ul>
 *   <li>A step throws an exception. Without this the exception stops the robot
 *       code, which then restarts in the middle of the match.</li>
 *   <li>{@code stopReason} returns a sentence, for example that the cameras say
 *       the robot is somewhere else.</li>
 * </ul>
 * Either way the reason goes to the Driver Station, and {@code onStop} puts the
 * mechanisms in a safe state. The swerve stops by itself once no command drives
 * it (see Swerve.periodic).
 */
public class AutoGuard extends WrapperCommand {

    private final Supplier<String> stopReason;
    private final Runnable onStop;
    private boolean stopped = false;

    /**
     * @param stopReason why the routine must stop now, or "" to keep going
     * @param onStop     runs after a routine was stopped early, and never after one that ended by itself
     */
    public AutoGuard(Command routine, Supplier<String> stopReason, Runnable onStop) {
        super(routine);
        this.stopReason = stopReason;
        this.onStop = onStop;
    }

    @Override
    public void initialize() {
        stopped = false;
        guard(super::initialize);
    }

    @Override
    public void execute() {
        guard(() -> {
            String reason = stopReason.get();
            if (!reason.isEmpty()) {
                stopped = true;
                DriverStation.reportError("[Auto] Stopped. " + reason, false);
            }
        });
        if (!stopped) {
            guard(super::execute);
        }
    }

    @Override
    public boolean isFinished() {
        if (!stopped) {
            boolean[] finished = {false};
            guard(() -> finished[0] = super.isFinished());
            return finished[0] || stopped;
        }
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        // The routine did not finish by itself if we stopped it, so tell its
        // steps that they were interrupted.
        guard(() -> super.end(interrupted || stopped));
        if (stopped) {
            onStop.run();
        }
    }

    /** Runs one step of the routine. An exception stops the routine and is reported. */
    private void guard(Runnable step) {
        try {
            step.run();
        } catch (RuntimeException ex) {
            stopped = true;
            DriverStation.reportError("[Auto] Stopped by an error: " + ex, ex.getStackTrace());
        }
    }
}
