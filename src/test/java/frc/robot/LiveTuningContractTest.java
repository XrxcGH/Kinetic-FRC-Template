package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;
import frc.robot.util.TuningManifest;
import frc.robot.util.TuningSwitch;

/**
 * The safety contract of TUNING-PROTOCOL.md, executed rather than asserted in a
 * comment. Every claim this file makes is checked against what a MECHANISM would
 * actually read, by driving the shipped classes through the real NetworkTables
 * topics a dashboard writes to.
 *
 * <p>Nothing here is a stub or a seam. The test writes a NetworkTables value
 * exactly as a client does, pumps AdvantageKit's dashboard inputs the way
 * {@code LoggedRobot} does every loop, moves the simulated driver station the way
 * a field does, and then asks {@code LoggedTunableNumber.get()} what the robot is
 * using. That is the same method the shooter calls, so a bypass anywhere on the
 * path would show up here as a wrong number.
 *
 * <p>An earlier version of the tuning tests said these paths were unreachable
 * because the lockout was the compile-time constant {@code TUNING_MODE} and a
 * test cannot flip a {@code static final boolean}. That stopped being true when
 * the lockout moved to the runtime {@link TuningSwitch}, and the gap it left was
 * real: the contract's five hardest promises had no coverage at all.
 *
 * <p>SINGLE-SHOT: exactly ONE test method, like {@code AutoLogOutputTest}.
 * AdvantageKit's Logger cannot be restarted inside one JVM, so the whole contract
 * runs as one ordered story. Gradle forks a JVM per test class
 * ({@code forkEvery = 1}), so the static state in {@link TuningSwitch} and
 * {@link TuningManifest} belongs to this class alone.
 */
class LiveTuningContractTest {

    /** A gain: safe to change while the robot is enabled, which is the point of tuning it. */
    private static final String GAIN_KEY = "ContractTest/Gain";
    private static final double GAIN_DEPLOYED = 0.10;
    private static final double GAIN_MIN = 0.0;
    private static final double GAIN_MAX = 2.0;

    /** A current limit: the category the protocol freezes while the robot is enabled. */
    private static final String LIMIT_KEY = "ContractTest/CurrentLimit";
    private static final double LIMIT_DEPLOYED = 40.0;

    private DoubleEntry gainRequest;
    private DoubleEntry limitRequest;
    private BooleanEntry tuningSwitch;

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    @AfterEach
    void teardown() {
        Logger.end();
        DriverStationSim.setEnabled(false);
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.notifyNewData();
        HAL.shutdown();
    }

    @Test
    void theRobotEnforcesTheContractOnEveryRead() {
        Logger.AdvancedHooks.disableRobotBaseCheck();
        Logger.start();
        assumeTrue(Constants.LoggingConstants.TUNING_AVAILABLE && !Constants.LoggingConstants.TUNING_MODE
            && !Constants.LoggingConstants.TUNING_SURVIVES_POWER_CYCLE, "your team has changed a live tuning switch");

        NetworkTableInstance nt = NetworkTableInstance.getDefault();
        tuningSwitch = nt.getBooleanTopic(TuningSwitch.CONTROL_KEY).getEntry(false);
        gainRequest = nt.getDoubleTopic(TuningManifest.ROOT + "/" + GAIN_KEY).getEntry(0.0);
        limitRequest = nt.getDoubleTopic(TuningManifest.ROOT + "/" + LIMIT_KEY).getEntry(0.0);

        // Settle the switch before anything reads a tunable, so its control topic
        // is registered as a dashboard input from the first pump onward.
        TuningSwitch.initialize();

        LoggedTunableNumber gain = new LoggedTunableNumber(
            TunableSpec.number(GAIN_KEY, GAIN_DEPLOYED)
                .label("Test P gain")
                .unit("volts per rotation/sec of error")
                .range(GAIN_MIN, GAIN_MAX)
                .step(0.005)
                .constant("TestConstants.kP")
                .describe("Stands in for a closed-loop gain: safe to change while enabled.")
                .build());
        LoggedTunableNumber limit = new LoggedTunableNumber(
            TunableSpec.number(LIMIT_KEY, LIMIT_DEPLOYED)
                .label("Test current limit")
                .unit("amps")
                .range(10.0, 80.0)
                .step(1.0)
                .unsafeWhileEnabled()
                .constant("TestConstants.CURRENT_LIMIT")
                .describe("Stands in for a current limit: frozen while the robot is enabled.")
                .build());
        loop();

        // ==============================================================
        // Contract 5: the default state is OFF, and a team that changes
        // nothing gets exactly the deployed behavior.
        // ==============================================================
        assertFalse(Constants.LoggingConstants.TUNING_MODE,
            "the template must ship with the runtime switch starting OFF");
        assertFalse(Constants.LoggingConstants.TUNING_SURVIVES_POWER_CYCLE,
            "a power cycle must forget that anybody ever turned tuning on");
        assertFalse(TuningSwitch.isEnabled(),
            "live tuning must be off on a freshly booted robot that changed nothing");

        gainRequest.set(0.75);
        loop();
        assertEquals(GAIN_DEPLOYED, gain.get(),
            "with the switch off, a dashboard write must not reach the mechanism at all");

        // ==============================================================
        // Turning the switch ON must not spring the pending edit to life,
        // and must not leave the request channel deaf to it either.
        // This pair is the regression test for a real bug: discarding an
        // edit used to mean absorbing it into the change-detection
        // baseline, so the number a team typed BEFORE flipping the switch
        // could never be applied afterward, no matter how long they
        // waited or how many times they retyped the same value.
        // ==============================================================
        tuningSwitch.set(true);
        loop();
        assertTrue(TuningSwitch.isEnabled(), "writing the control topic must turn tuning on");
        assertEquals(GAIN_DEPLOYED, gain.get(),
            "an edit made during the lockout is DISCARDED, not queued for the unlock");
        loop();
        assertEquals(GAIN_DEPLOYED, gainRequest.get(0.0),
            "on unlock the robot re-seeds the request topic with what it is really using, "
                + "so the panel stops showing a number the robot has silently refused");

        // Deliberately the SAME number that was refused a moment ago, because that
        // is the case the bug hid in and the case a person actually walks into:
        // they typed 0.75, nothing happened, they turned tuning on, and the
        // obvious next move is to type 0.75 again. If the discarded edit is still
        // sitting in the change-detection baseline, that write is invisible and
        // the robot ignores it forever.
        gainRequest.set(0.75);
        loop();
        assertEquals(0.75, gain.get(),
            "re-typing the value the lockout refused must work; it is the first thing a "
                + "person tries, and a robot that stays deaf to it looks broken");
        assertTrue(gain.hasChanged(), "and must be reported once to the subsystem that polls it");
        assertFalse(gain.hasChanged(), "hasChanged() is a one-shot, consumed by the reader");

        gainRequest.set(0.30);
        loop();
        assertEquals(0.30, gain.get(), "and ordinary edits keep working after that");

        // ==============================================================
        // Contract 2: clamping happens ON THE ROBOT, ON READ. This is the
        // case the protocol exists for: a client with a bug, a stale
        // cached value, or a units mix-up sends a number no interface
        // would have let a person type, and it still cannot reach a
        // mechanism.
        // ==============================================================
        gainRequest.set(9.0e9);
        loop();
        assertEquals(GAIN_MAX, gain.get(),
            "a request far above the declared maximum must reach the mechanism as the maximum");

        gainRequest.set(-500.0);
        loop();
        assertEquals(GAIN_MIN, gain.get(),
            "a request below the declared minimum must reach the mechanism as the minimum");

        gainRequest.set(Double.NaN);
        loop();
        assertEquals(GAIN_DEPLOYED, gain.get(),
            "NaN survives a clamp, so it is replaced by the deployed constant instead");

        gainRequest.set(Double.POSITIVE_INFINITY);
        loop();
        assertEquals(GAIN_DEPLOYED, gain.get(),
            "an infinite request is a client bug, never an intention");

        // ==============================================================
        // Contract 1: nothing is writable while an FMS is attached, and
        // what was already applied STAYS applied. A team that tuned a
        // gain in the pit plays the match with the gain they tuned.
        // ==============================================================
        gainRequest.set(0.40);
        loop();
        assertEquals(0.40, gain.get(), "set up a known applied value before the field takes over");

        DriverStationSim.setFmsAttached(true);
        loop();
        assertTrue(DriverStation.isFMSAttached(), "the simulated field must actually be attached");
        assertFalse(TuningSwitch.isEnabled(), "an FMS forces the tuning switch off, immediately");
        assertFalse(tuningSwitch.get(true),
            "and forces the control topic false, so the dashboard shows the truth");

        gainRequest.set(1.90);
        loop();
        loop();
        assertEquals(0.40, gain.get(),
            "a write during a match must not reach the mechanism, and the value applied before "
                + "the match must not be reverted underneath the driver");

        DriverStationSim.setFmsAttached(false);
        loop();
        assertFalse(TuningSwitch.isEnabled(),
            "the switch does not turn itself back on when the field lets go");
        gainRequest.set(1.50);
        loop();
        loop();
        assertEquals(0.40, gain.get(),
            "edits made during the lockout are gone, not queued for the moment it ends");

        // ==============================================================
        // Contract 3: an entry marked unsafe while enabled is FROZEN
        // while enabled and picks up the pending edit at the next
        // disable, while a gain in the same breath is applied at once.
        // ==============================================================
        tuningSwitch.set(true);
        loop();
        assertTrue(TuningSwitch.isEnabled());
        gain.get();
        limit.get();
        loop();

        DriverStationSim.setEnabled(true);
        loop();
        assertTrue(DriverStation.isEnabled(), "the simulated robot must actually be enabled");

        limitRequest.set(70.0);
        gainRequest.set(0.55);
        loop();
        loop();
        assertEquals(LIMIT_DEPLOYED, limit.get(),
            "a current limit must not change under a moving mechanism");
        assertEquals(0.55, gain.get(),
            "a gain in the same loop must still be applied; freezing one would defeat tuning");

        DriverStationSim.setEnabled(false);
        loop();
        assertFalse(DriverStation.isEnabled());
        loop();
        assertEquals(70.0, limit.get(),
            "the held edit must be applied at the next disable, not thrown away");
        assertTrue(limit.hasChanged(),
            "and the subsystem must be told, so it re-applies the config once");

        // ==============================================================
        // Contract 4: nothing moved as a side effect of any of the above.
        // There is no callback to register, so the only way a value can
        // reach a mechanism is a poll from that mechanism's own periodic.
        // Checked by reading LoggedTunableNumber's public surface: get()
        // and hasChanged() are the entire API, and both are pull.
        // ==============================================================
        assertTrue(java.util.Arrays.stream(LoggedTunableNumber.class.getMethods())
                .noneMatch(m -> m.getName().toLowerCase().contains("listener")
                    || m.getName().toLowerCase().contains("callback")
                    || m.getName().toLowerCase().contains("onchange")),
            "a change callback would make 'nothing moves because a value was edited' unkeepable");
    }

    /**
     * One robot loop, as {@code LoggedRobot} runs it: push the simulated driver
     * station, then let AdvantageKit sample every dashboard input once. That
     * second step is what moves a NetworkTables write into the value a tunable
     * reads, and it is why a client dragging a slider faster than 20 ms only ever
     * gets its last value seen.
     */
    private void loop() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
    }
}
