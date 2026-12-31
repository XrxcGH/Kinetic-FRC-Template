package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import frc.robot.RobotHarness.Mode;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.leds.LEDs;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.vision.Vision;
import frc.robot.util.BootSeed;
import frc.robot.util.ZeroWatch;

/**
 * A mechanism that is built but not in the list of RobotContainer would keep its last command
 * when the robot is disabled, and move by itself at the next enable. This finds it.
 */
class MechanismListTest {

    /** They have their own calls, and none of them is a mechanism. */
    private static final Set<Class<?>> OTHERS = Set.of(Swerve.class, Vision.class, LEDs.class);

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }

    @Test
    void everySubsystemThatIsBuiltIsInTheList() throws ReflectiveOperationException {
        List<Object> found = new ArrayList<>();
        for (Field field : RobotContainer.class.getDeclaredFields()) {
            if (!field.getType().getName().startsWith("frc.robot.subsystems.") || OTHERS.contains(field.getType())) {
                continue;
            }
            assertTrue(Mechanism.class.isAssignableFrom(field.getType()), field.getType().getSimpleName()
                + " must say \"implements Mechanism\", or stand in OTHERS here with a reason");
            field.setAccessible(true);
            Object mechanism = field.get(h.robot);
            assertTrue(h.robot.mechanismsForTest().contains(mechanism), "in RobotContainer, write " + field.getName()
                + " = add(new " + field.getType().getSimpleName() + "(...)): nothing stops it when the robot is disabled");
            found.add(mechanism);
        }
        assertEquals(h.robot.mechanismsForTest().size(), found.size(), "each one once, and each one in a field");
    }

    @Test
    void theOtherTestsKnowEveryMechanism() {
        assertEquals(h.robot.mechanismsForTest().stream().map(Mechanism::getName).sorted().toList(),
            new FakeMechanisms().mechanisms.stream().map(Mechanism::getName).sorted().toList(), "see FakeMechanisms");
    }

    /** One that counts a position must have a Part, or no test looks at where it goes. */
    @Test
    void everyMechanismThatCountsAPositionHasAPart() {
        FakeMechanisms fake = new FakeMechanisms();
        for (Mechanism mechanism : fake.mechanisms) {
            boolean counts = List.of(mechanism.getClass().getDeclaredFields()).stream()
                .anyMatch(f -> f.getType() == ZeroWatch.class);
            boolean known = fake.parts.stream().anyMatch(p -> p.name.equalsIgnoreCase(mechanism.getName()));
            assertTrue(counts || !known, mechanism.getName() + " has a Part in FakeMechanisms, but its class has no ZeroWatch. "
                + "If it holds a position, leave the Part in, and copy our Arm again, or add a ZeroWatch as in Arm.java (README, "
                + "\"Updating your copy\", step 5): without one, it drives on with a wrong zero after its motor controller "
                + "restarts. If it only spins, like a shooter or rollers, take its Part out.");
            assertTrue(known || !counts, mechanism.getName() + " counts a position: add a Part for it in FakeMechanisms");
        }
    }

    /** On a real robot such a mechanism stays switched off, and nothing would show that before the first deploy. */
    @Test
    void theRealRobotCanTrustEveryMechanism() throws ReflectiveOperationException {
        for (Mechanism mechanism : h.robot.mechanismsForTest()) {
            for (Field field : mechanism.getClass().getDeclaredFields()) {
                if (field.getType() == ZeroWatch.class) {
                    field.setAccessible(true);
                    Field name = ZeroWatch.class.getDeclaredField("mechanism");
                    name.setAccessible(true);
                    assertNotNull(BootSeed.zero((String) name.get(field.get(mechanism))), mechanism.getName() + ": its IO class "
                        + "does not ask BootSeed, or with another name than its ZeroWatch has. Use the NAME of its IO interface "
                        + "for both. With an absolute encoder, keep the BootSeed lines too (Sensors.java, entry 6)");
                }
            }
        }
    }

    @Test
    void disablingStopsEveryMechanismAndTheLoopRunsAll() {
        List<String> calls = new ArrayList<>();
        Mechanism spy = new Mechanism() {
            @Override public String getName() { return "Spy"; }
            @Override public void periodic() { calls.add("periodic"); }
            @Override public void stop() { calls.add("stop"); }
            @Override public void holdStill() { calls.add("holdStill"); }
            @Override public boolean isConnected() { return true; }
            @Override public boolean isZeroLost() { return false; }
            @Override public boolean isNearStowed() { return true; }
        };
        h.setMode(Mode.TELEOP);
        h.robot.mechanismsForTest().add(spy);
        try {
            h.run(Constants.LOOP_PERIOD_SECS);
            assertEquals(List.of("periodic"), calls);
            h.setMode(Mode.TEST);
            h.run(Constants.LOOP_PERIOD_SECS);
            assertTrue(calls.contains("holdStill"), "entering Test mode: " + calls);
            h.setMode(Mode.DISABLED);
            assertTrue(calls.contains("stop"), "disabling: " + calls);
        } finally {
            h.robot.mechanismsForTest().remove(spy);
        }
    }
}
