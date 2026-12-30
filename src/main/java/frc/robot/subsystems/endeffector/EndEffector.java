package frc.robot.subsystems.endeffector;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import frc.robot.Constants.EndEffectorConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a roller "claw"/gripper end
 * effector (Kraken X60) that grabs, holds, and releases a game piece. Capture
 * detection is NOT owned here - wire a sensor from the {@link frc.robot.Sensors}
 * catalog into the {@link frc.robot.Superstructure}.
 */
public class EndEffector implements Mechanism {

    private final EndEffectorIO io;
    private final EndEffectorIOInputsAutoLogged inputs = new EndEffectorIOInputsAutoLogged();

    private double commandedSpeed = 0.0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. See TUNING-PROTOCOL.md for the contract.
    //
    // "Grab harder", "hold lighter" and "spit it out faster" are things a drive
    // team asks for between matches, and every one of them is one number. The
    // group is shared with the elevator, arm and wrist because this is the hand
    // on the end of them: the grip that works is the grip that works at the arm
    // angle beside it.
    // ------------------------------------------------------------------
    private static final String GROUP = "Reaching and placing";

    private final LoggedTunableNumber intakeSpeed = new LoggedTunableNumber(
        TunableSpec.number("EndEffector/IntakeSpeed", EndEffectorConstants.INTAKE_SPEED)
            .label("Claw: grab speed")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.0, 1.0)
            .step(0.05)
            .constant("EndEffectorConstants.INTAKE_SPEED")
            .describe("How fast the rollers spin inwards to pull a game piece in. Raise it if "
                    + "pieces bounce off instead of being drawn in; lower it if they are being "
                    + "flung straight back out again.")
            .build());
    private final LoggedTunableNumber holdSpeed = new LoggedTunableNumber(
        TunableSpec.number("EndEffector/HoldSpeed", EndEffectorConstants.HOLD_SPEED)
            .label("Claw: holding squeeze")
            .group(GROUP)
            .unit("fraction of full power")
            // A "hold" is a stalled motor, so the ceiling is deliberately low.
            // Anything above about a third of full power is not a squeeze, it is
            // a motor being cooked to keep hold of something.
            .range(0.0, 0.3)
            .step(0.01)
            .constant("EndEffectorConstants.HOLD_SPEED")
            .describe("The gentle constant squeeze that keeps a piece from falling out while "
                    + "the robot drives. Raise it if pieces slip out over bumps; lower it if "
                    + "the motor gets hot or the piece gets crushed.")
            .build());
    private final LoggedTunableNumber scoreSpeed = new LoggedTunableNumber(
        TunableSpec.number("EndEffector/ScoreSpeed", EndEffectorConstants.SCORE_SPEED)
            .label("Claw: release speed")
            .group(GROUP)
            .unit("fraction of full power, negative")
            .range(-1.0, 0.0)
            .step(0.05)
            .constant("EndEffectorConstants.SCORE_SPEED")
            .describe("How fast the rollers spin outwards to place or throw a piece. It is "
                    + "negative because that is the opposite direction to grabbing. Nearer to "
                    + "minus one throws harder.")
            .build());

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("EndEffector/SupplyCurrentLimit", Resolved.EndEffector.supplyCurrentLimit())
            .label("Claw: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("EndEffector/SupplyCurrentLimit"), LiveRanges.max("EndEffector/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("EndEffectorConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("EndEffector/SupplyCurrentLimit",
                    "How much current the claw may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("EndEffector/StatorCurrentLimit", Resolved.EndEffector.statorCurrentLimit())
            .label("Claw: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("EndEffector/StatorCurrentLimit"), LiveRanges.max("EndEffector/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("EndEffectorConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("EndEffector/StatorCurrentLimit",
                    "This is the number a claw actually squeezes at, because a claw holding "
                    + "a piece is a stalled motor by definition. Lower it if the motor gets "
                    + "hot while just holding something. Takes effect the next time the robot "
                    + "is disabled."))
            .build());

    public EndEffector(EndEffectorIO io) {
        this.io = io;
    }

    @Override public String getName() { return "EndEffector"; }
    @Override public void holdStill() { stop(); }
    @Override public boolean isZeroLost() { return false; } // it counts no position
    @Override public boolean isNearStowed() { return true; } // it only spins

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("EndEffector", inputs);
        // Declared unsafeWhileEnabled, so these only ever report a change while
        // the robot is DISABLED; the edit is held until then. Re-applying a config
        // does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        io.setDutyCycle(commandedSpeed);
    }

    public void intake() { setSpeed(intakeSpeed.get()); }
    public void hold() { setSpeed(holdSpeed.get()); }
    public void score() { setSpeed(scoreSpeed.get()); }
    @Override
    public void stop() { setSpeed(0); }

    public void setSpeed(double dutyCycle) { commandedSpeed = dutyCycle; }

    @AutoLogOutput(key = "EndEffector/CommandedSpeed")
    public double getCommandedSpeed() { return commandedSpeed; }
    public double getCurrent() { return inputs.supplyCurrentAmps; }
    @Override
    public boolean isConnected() { return inputs.connected; }
}
