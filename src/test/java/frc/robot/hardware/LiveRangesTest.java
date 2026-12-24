package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

import frc.robot.hardware.HardwareValidation.LiveRange;
import frc.robot.hardware.LiveRanges.Declared;

/**
 * The live ranges that follow the hardware (design 2.7 and 4.1): every
 * resolved tunable has one, every subsystem reads its range from the table
 * instead of typing a second copy, a kV range grows with the derived kV, and a
 * current range shrinks to the motor's ceiling.
 */
class LiveRangesTest {

    private static HardwareSelection.Builder base() {
        HardwareSelection.Builder b = ReferenceRobot.selection().toBuilder();
        b.vendorLibraries = EnumSet.allOf(VendorLibrary.class);
        return b;
    }

    private static LiveRange range(Resolved r, String key) {
        for (LiveRange range : LiveRanges.of(r)) {
            if (range.key().equals(key)) {
                return range;
            }
        }
        throw new AssertionError("no range for " + key);
    }

    @Test
    void everyResolvedTunableHasARange() {
        List<String> missing = new ArrayList<>();
        for (Resolved.MechanismValues m : ReferenceRobot.resolved().mechanisms()) {
            for (Resolved.Value v : m.values().values()) {
                if (!LiveRanges.has(v.key())) {
                    missing.add(v.key());
                }
            }
        }
        assertTrue(missing.isEmpty(), "resolved tunables with no LiveRanges entry: " + missing);
    }

    /**
     * The subsystem that declares a tunable reads its range from the table, so
     * the boot check and the robot can never hold a default to different ranges.
     */
    @Test
    void everySubsystemReadsItsRangeFromTheTable() throws Exception {
        Path root = Path.of("src", "main", "java", "frc", "robot");
        StringBuilder all = new StringBuilder();
        try (Stream<Path> files = Files.walk(root)) {
            for (Path f : (Iterable<Path>) files::iterator) {
                if (f.toString().endsWith(".java")) {
                    all.append(Files.readString(f)).append('\n');
                }
            }
        }
        String src = all.toString();
        List<String> problems = new ArrayList<>();
        for (Declared d : LiveRanges.declared()) {
            int at = src.indexOf("TunableSpec.number(\"" + d.key() + "\"");
            if (at < 0) {
                problems.add(d.key() + ": no TunableSpec declares it");
                continue;
            }
            int end = src.indexOf(".build()", at);
            String spec = src.substring(at, end);
            String expected = ".range(LiveRanges.min(\"" + d.key() + "\"), LiveRanges.max(\"" + d.key() + "\"))";
            if (!spec.contains(expected)) {
                problems.add(d.key() + ": its spec does not read " + expected);
            }
        }
        assertTrue(problems.isEmpty(), String.join("\n", problems));
    }

    @Test
    void theShippedDefaultsSitInsideTheirRanges() {
        Resolved r = ReferenceRobot.resolved();
        for (LiveRange range : LiveRanges.of(r)) {
            Resolved.Value v = r.value(range.key());
            assertTrue(v != null, "no resolved value for " + range.key());
            assertTrue(v.value() >= range.min() && v.value() <= range.max(),
                range.key() + " = " + v.value() + " outside " + range.min() + " to " + range.max());
        }
    }

    @Test
    void aKvRangeGrowsWithTheDerivedKv() {
        Resolved r = ReferenceRobot.resolved();
        // Twice the derived value, rounded up to two figures, when that is above the declared top.
        // The seeds are the WPILib 2026 Kraken X60 curve (6000 rpm). Each kV is
        // typed (U6), but its range still makes room for a measured value.
        assertEquals(15.0, range(r, "Arm/kV").max(), 1e-12);       // 2 x 7.2
        assertEquals(11.0, range(r, "Elevator/kV").max(), 1e-12);  // 2 x 5.4
        assertEquals(9.6, range(r, "Wrist/kV").max(), 1e-12);      // 2 x 4.8
        assertEquals(5.0, range(r, "Turret/kV").max(), 1e-12);     // 2 x 2.4 is under the declared 5
        assertEquals(0.5, range(r, "Shooter/kV").max(), 1e-12);    // 2 x 0.12 is under the declared 0.5
        assertEquals(0.5, range(r, "Swerve/DriveKv").max(), 1e-12); // 2 x 0.1023 is under the declared 0.5
        assertEquals(0.0, range(r, "Arm/kV").min(), 0.0);
    }

    @Test
    void aCurrentRangeShrinksToTheMotorsCeiling() {
        HardwareSelection.Builder b = base();
        b.allMechanisms(Motor.NEO_550);
        Resolved r = Resolved.of(b.build());
        assertEquals(30.0, range(r, "Arm/SupplyCurrentLimit").max(), 0.0);
        assertEquals(30.0, range(r, "Climber/SupplyCurrentLimit").max(), 0.0);
        // A stator range is not a SPARK limit, so it stays as declared.
        assertEquals(120.0, range(r, "Arm/StatorCurrentLimit").max(), 0.0);

        // A TalonFX motor has no mechanism ceiling of its own: the declared top stands.
        assertEquals(60.0, range(ReferenceRobot.resolved(), "Arm/SupplyCurrentLimit").max(), 0.0);
        // A NEO's 80 A ceiling is above the declared 60 A top.
        HardwareSelection.Builder neo = base();
        neo.allMechanisms(Motor.NEO);
        assertEquals(60.0, range(Resolved.of(neo.build()), "Arm/SupplyCurrentLimit").max(), 0.0);

        // The swerve current tops are the fitted motor's ceiling.
        assertEquals(120.0, range(ReferenceRobot.resolved(), "Swerve/DriveCurrentLimit").max(), 0.0);
        assertEquals(60.0, range(ReferenceRobot.resolved(), "Swerve/SteerCurrentLimit").max(), 0.0);
        HardwareSelection.Builder neoDrive = base();
        neoDrive.driveMotor = Motor.NEO;
        assertEquals(80.0, range(Resolved.of(neoDrive.build()), "Swerve/DriveCurrentLimit").max(), 0.0);
        assertEquals(20.0, range(Resolved.of(neoDrive.build()), "Swerve/DriveCurrentLimit").min(), 0.0);
    }

    @Test
    void roundUpKeepsTwoFigures() {
        assertEquals(15.0, LiveRanges.roundUp(14.246), 1e-12);
        assertEquals(0.24, LiveRanges.roundUp(0.2374), 1e-12);
        assertEquals(9.5, LiveRanges.roundUp(9.5), 1e-12);
        assertEquals(11.0, LiveRanges.roundUp(10.68), 1e-12);
    }
}
