package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import frc.robot.util.TunableSpec;
import frc.robot.util.TuningManifest;

/**
 * Pins the parts of the tuning protocol (TUNING-PROTOCOL.md) that a unit test can
 * actually reach.
 *
 * <p>This class covers the METADATA layer, which is where a mistake is silent: a
 * range that does not contain its own default, a declared entry nobody wrote a
 * description for, or a manifest that is not valid JSON all reach a robot looking
 * fine.
 *
 * <p>The runtime half of the contract - the clamp, the NaN rejection, the FMS
 * lockout and the enabled-freeze - lives in
 * {@code LiveTuningContractTest}, which drives the real NetworkTables topics and
 * the simulated driver station. It used to live nowhere: the lockout was the
 * compile-time constant {@code TUNING_MODE}, a {@code static final boolean} the
 * compiler inlines, and a test cannot flip one. Moving the lockout to the runtime
 * {@code TuningSwitch} made those paths reachable, so the honest gap that note
 * described is closed rather than restated.
 */
class TunableSpecTest {

    @Test
    void aDeclaredSpecCarriesEverythingAClientNeeds() {
        TunableSpec spec = TunableSpec.number("Shooter/kP", 0.1)
            .label("Shooter P gain")
            .unit("volts per rotation/sec of error")
            .range(0.0, 2.0)
            .step(0.005)
            .constant("ShooterConstants.kP")
            .describe("How hard the shooter fixes a speed error.")
            .build();

        assertEquals("Shooter", spec.group(), "group defaults to the key's first segment");
        assertEquals(0.0, spec.minimum());
        assertEquals(2.0, spec.maximum());
        assertTrue(spec.declared());
        assertTrue(spec.safeWhileEnabled(), "a gain is safe to change while enabled");

        StringBuilder json = new StringBuilder();
        appendJson(spec, json);
        String text = json.toString();
        assertTrue(text.contains("\"key\":\"Shooter/kP\""), text);
        assertTrue(text.contains("\"min\":0.0"), text);
        assertTrue(text.contains("\"max\":2.0"), text);
        assertTrue(text.contains("\"safeWhileEnabled\":true"), text);
        assertTrue(text.contains("\"applied\":\"" + TuningManifest.appliedPath("Shooter/kP") + "\""),
            "every entry must name the topic that reports what the robot is really using");
    }

    @Test
    void aRangeMustContainItsOwnDefault() {
        // The failure this catches: a range is tightened during review, the shipped
        // constant is now outside it, and the robot silently runs a clamped gain
        // that matches nothing in Constants.java.
        assertThrows(IllegalArgumentException.class,
            () -> TunableSpec.number("Arm/kP", 40.0)
                .range(0.0, 10.0)
                .describe("x")
                .build());
    }

    @Test
    void aDeclaredSpecMustBeExplainedInEnglish() {
        assertThrows(IllegalArgumentException.class,
            () -> TunableSpec.number("Arm/kP", 1.0).range(0.0, 10.0).build(),
            "a declared entry with no description is a raw NT key wearing a hat");
    }

    @Test
    void aDeclaredSpecMustSayWhatItsRangeIs() {
        // The failure this catches is quiet, which is why it has to throw. A
        // declared entry publishes declared: true, and TUNING-PROTOCOL.md tells a
        // client to read that as "these bounds were considered, draw a slider".
        // Forget range() and the entry inherits the plus-or-minus-1000 backstop,
        // which is not a range anybody chose, and the client cheerfully draws a
        // control that sweeps a gain from -1000 to 1000.
        assertThrows(IllegalArgumentException.class,
            () -> TunableSpec.number("Arm/kP", 1.0).describe("x").build(),
            "a declared entry that never stated its bounds must not reach a client "
                + "wearing the badge that says its bounds are trustworthy");
    }

    @Test
    void boundsMustBeFinite() {
        assertThrows(IllegalArgumentException.class,
            () -> TunableSpec.number("Arm/kP", 1.0)
                .range(0.0, Double.POSITIVE_INFINITY)
                .describe("x")
                .build(),
            "an infinite bound is not a bound, and it also produces invalid JSON");
    }

    @Test
    void theProtocolsOwnKeyPrefixIsReserved() {
        assertThrows(IllegalArgumentException.class,
            () -> TunableSpec.number(TuningManifest.RESERVED_PREFIX + "Manifest", 1.0)
                .range(0.0, 2.0)
                .describe("x")
                .build(),
            "a tunable must not be able to collide with /Tuning/_Manifest and friends");
    }

    @Test
    void theOldConstructorsStillProduceABoundedEntry() {
        // Contract 2 of the safety spec: EVERY tunable has a finite range the robot
        // enforces, including the ones declared before this protocol existed.
        TunableSpec spec = TunableSpec.legacy("Arm/kP", 40.0);
        assertFalse(spec.declared(), "no human wrote this one, and a client must be told so");
        assertTrue(Double.isFinite(spec.minimum()) && Double.isFinite(spec.maximum()));
        assertTrue(spec.minimum() <= 40.0 && spec.maximum() >= 40.0,
            "the backstop must never exclude the value that is actually deployed");
        assertTrue(spec.safeWhileEnabled(),
            "documented default: undeclared tunables are assumed to be gains");
    }

    @Test
    void aLegacyDefaultBeyondTheBackstopStillFitsInsideItsOwnRange() {
        // A team whose constant is bigger than the backstop must not have it
        // clamped down to 1000 the first time anything reads it.
        TunableSpec spec = TunableSpec.legacy("Weird/Huge", 5000.0);
        assertTrue(spec.maximum() >= 5000.0);
    }

    /** {@code appendJson} is package-private to util, so go through the manifest. */
    private static void appendJson(TunableSpec spec, StringBuilder out) {
        TuningManifest.register(spec, () -> spec.defaultValue());
        out.append(TuningManifest.toJson());
    }
}
