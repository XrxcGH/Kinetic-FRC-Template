package frc.robot.subsystems.indexer;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import frc.robot.Constants.IndexerConstants;
import frc.robot.hardware.LiveRanges;
import frc.robot.hardware.Resolved;
import frc.robot.subsystems.Mechanism;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;

/**
 * EXAMPLE MECHANISM (state-based + AdvantageKit IO): a conveyor/indexer roller
 * (Kraken X60) that moves game pieces toward the shooter. Staging detection is
 * NOT owned here - wire a sensor from the {@link frc.robot.Sensors} catalog into
 * the {@link frc.robot.Superstructure}.
 *
 * NO JAM DETECTION HERE, on purpose. An indexer jams for the same reasons an
 * intake does, and {@code Intake.updateJamDetection} is the detector to copy:
 * add stator current and velocity to the inputs above it, then bring the four
 * ROLLER_STALL / UNJAM constants (and their live tunables) with it. It is left
 * out of the template so the pattern is written once, in the place a jam most
 * often happens.
 */
public class Indexer implements Mechanism {

    private final IndexerIO io;
    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();

    private double commandedSpeed = 0.0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. See TUNING-PROTOCOL.md for the contract.
    //
    // Feed speed is a genuine match-day knob and it is the one to reach for
    // first: too slow and the shooter sits waiting with a piece behind it, too
    // fast and two pieces arrive at the flywheel at once. Grouped with the intake
    // because they are the same job - getting a piece from the floor to the
    // shooter - even though they are two separate motors in two packages.
    // ------------------------------------------------------------------
    private static final String GROUP = "Picking up game pieces";

    private final LoggedTunableNumber feedSpeed = new LoggedTunableNumber(
        TunableSpec.number("Indexer/FeedSpeed", IndexerConstants.FEED_SPEED)
            .label("Indexer: feed-the-shooter speed")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.0, 1.0)
            .step(0.05)
            .constant("IndexerConstants.FEED_SPEED")
            .describe("How fast pieces are pushed into the shooter once it is up to speed. "
                    + "Raise it if the shooter is waiting on the indexer; lower it if two "
                    + "pieces arrive together and one comes out badly.")
            .build());
    private final LoggedTunableNumber intakeSpeed = new LoggedTunableNumber(
        TunableSpec.number("Indexer/IntakeSpeed", IndexerConstants.INTAKE_SPEED)
            .label("Indexer: take-from-the-intake speed")
            .group(GROUP)
            .unit("fraction of full power")
            .range(0.0, 1.0)
            .step(0.05)
            .constant("IndexerConstants.INTAKE_SPEED")
            .describe("How fast the conveyor pulls a piece up from the intake and stages it. "
                    + "Usually slower than the feed speed, so a piece arrives under control "
                    + "rather than being shot straight through.")
            .build());
    private final LoggedTunableNumber ejectSpeed = new LoggedTunableNumber(
        TunableSpec.number("Indexer/EjectSpeed", IndexerConstants.EJECT_SPEED)
            .label("Indexer: spit-it-back-out speed")
            .group(GROUP)
            .unit("fraction of full power, negative")
            .range(-1.0, 0.0)
            .step(0.05)
            .constant("IndexerConstants.EJECT_SPEED")
            .describe("How fast the conveyor runs backwards to get rid of a piece the robot "
                    + "does not want. It is negative because that is the opposite direction to "
                    + "feeding.")
            .build());

    // ---- Frozen while the robot is enabled ----
    private final LoggedTunableNumber supplyCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Indexer/SupplyCurrentLimit", Resolved.Indexer.supplyCurrentLimit())
            .label("Indexer: battery current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Indexer/SupplyCurrentLimit"), LiveRanges.max("Indexer/SupplyCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IndexerConstants.SUPPLY_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Indexer/SupplyCurrentLimit",
                    "How much current the indexer may draw from the battery. Protects the "
                    + "battery and the breaker, not the motor. Takes effect the next time the "
                    + "robot is disabled."))
            .build());
    private final LoggedTunableNumber statorCurrentLimit = new LoggedTunableNumber(
        TunableSpec.number("Indexer/StatorCurrentLimit", Resolved.Indexer.statorCurrentLimit())
            .label("Indexer: motor current limit")
            .group(GROUP)
            .unit("amps")
            .range(LiveRanges.min("Indexer/StatorCurrentLimit"), LiveRanges.max("Indexer/StatorCurrentLimit"))
            .step(1.0)
            .unsafeWhileEnabled()
            .constant("IndexerConstants.STATOR_CURRENT_LIMIT")
            .describe(Resolved.currentLimitText("Indexer/StatorCurrentLimit",
                    "The limit that protects the motor when a piece wedges in the conveyor "
                    + "and stalls it. Lower it if the motor gets hot. Takes effect the next "
                    + "time the robot is disabled."))
            .build());

    public Indexer(IndexerIO io) {
        this.io = io;
    }

    @Override public String getName() { return "Indexer"; }
    @Override public void holdStill() { stop(); }
    @Override public boolean isZeroLost() { return false; } // it counts no position
    @Override public boolean isNearStowed() { return true; } // it only spins

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Indexer", inputs);
        // Declared unsafeWhileEnabled, so these only ever report a change while
        // the robot is DISABLED; the edit is held until then. Re-applying a config
        // does not command motion.
        if (supplyCurrentLimit.hasChanged() | statorCurrentLimit.hasChanged() | inputs.restarted) {
            io.setCurrentLimits(supplyCurrentLimit.get(), statorCurrentLimit.get());
        }
        io.setDutyCycle(commandedSpeed);
    }

    public void feed() { setSpeed(feedSpeed.get()); }
    public void intake() { setSpeed(intakeSpeed.get()); }
    public void eject() { setSpeed(ejectSpeed.get()); }
    @Override
    public void stop() { setSpeed(0); }

    public void setSpeed(double dutyCycle) { commandedSpeed = dutyCycle; }

    @AutoLogOutput(key = "Indexer/CommandedSpeed")
    public double getCommandedSpeed() { return commandedSpeed; }
    public double getCurrent() { return inputs.supplyCurrentAmps; }
    @Override
    public boolean isConnected() { return inputs.connected; }
}
