package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledOnOs;
import org.junit.jupiter.api.condition.OS;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** When the robot may say "this mechanism is at its starting position". */
class BootSeedTest {
    private static final BootSeed.Zero ARM = BootSeed.spark("Arm", 16, false, -60.0, 6.0, 2.0, "deg");
    private static final BootSeed.Zero LIFT = BootSeed.spark("Lift", 14, false, 0.0, 0.2, 0.5, "in");

    private static final Supplier<String> REAL_BOOT_ID = BootSeed.bootId; // before a test changes it

    @TempDir Path folder;
    private static final List<String> CONSOLE = new ArrayList<>();
    private static final Consumer<String> REAL_CONSOLE = BootSeed.console;

    @BeforeEach
    void theRobotIsTurnedOn() {
        assertTrue(HAL.initialize(500, 0)); // for its clock
        BootSeed.folder = folder;
        BootSeed.bootId = () -> "boot-1";
        BootSeed.console = CONSOLE::add;
        BootSeed.startOver();
    }

    @AfterEach
    void likeASimulation() {
        BootSeed.folder = null;
        BootSeed.realRobot = false;
        BootSeed.console = REAL_CONSOLE;
        BootSeed.startOver();
    }

    private Path note(String mechanism) { return folder.resolve("frc-zero-" + mechanism); }

    /** The code starts and finds this count. Returns what it does with it. */
    private static String start(BootSeed.Zero zero, double reading) {
        return start(zero, reading, true);
    }

    /** The same, and a SPARK says whether it was just turned on. */
    private static String start(BootSeed.Zero zero, double reading, boolean turnedOn) {
        BootSeed.startOver();
        BootSeed.askIfTurnedOn(zero.mechanism(), 0.0, () -> turnedOn);
        boolean seeds = BootSeed.isFreshPowerCycle(zero, reading);
        assertFalse(seeds && BootSeed.gaveNoPosition(zero.mechanism()));
        return seeds ? "sets the start" : BootSeed.gaveNoPosition(zero.mechanism()) ? "off" : "keeps";
    }

    /** It stays off, and the console says this. */
    private static void staysOff(String because, BootSeed.Zero zero, double reading, String what) {
        CONSOLE.clear();
        assertEquals("off", start(zero, reading), what);
        String why = BootSeed.whyOff(zero.mechanism());
        assertTrue(why.contains(because), what + ": " + why);
        assertTrue(CONSOLE.size() == 1 && CONSOLE.get(0).contains(why), what + ": " + CONSOLE);
    }

    /** The robot was turned on, and the mechanism went there. */
    private static void ran(BootSeed.Zero zero, double... positions) {
        assertEquals("sets the start", start(zero, 0.0));
        for (double position : positions) {
            BootSeed.remember(zero.mechanism(), position, false);
        }
    }

    // One test for each row of the table in BootSeed.

    @Test
    void row1NoPosition() {
        staysOff("sent no position", ARM, Double.NaN, "");
        staysOff("or its motor controller did not answer", ARM, 0.0, "its wire is back after the next deploy, but it never had a zero");
        BootSeed.folder = null;
        assertEquals("off", start(ARM, Double.NaN), "also without notes");
    }

    @Test
    void aRealRobotWithoutAFolderForNotesTrustsNothing() {
        BootSeed.folder = null;
        assertEquals("sets the start", start(ARM, 0.0), "a simulation needs no notes");
        BootSeed.realRobot = true;
        staysOff("keeps no notes", ARM, 0.0, "");
    }

    /** No test runs on a real robot, so this reads the line that asks. */
    @Test
    void theRobotAsksWhetherItIsReal() throws Exception {
        String code = Files.readString(Path.of("src", "main", "java", "frc", "robot", "util", "BootSeed.java"));
        assertTrue(code.contains("static boolean realRobot = RobotBase.isReal();"), "BootSeed.realRobot");
        assertTrue(code.contains("static Path folder = folderFor(realRobot);"), "BootSeed.folder");
    }

    @Test
    void row2ANoteThatCannotBeRead() throws Exception {
        String good = "v2 boot-1 0.0 " + LIFT.meaning();
        Files.writeString(note("lift"), good);
        assertEquals("keeps", start(LIFT, 0.0), "this is what a note looks like");
        for (String bad : new String[] {"", "812.55 NEAR_ZERO", "812.55 AWAY", "v1" + good.substring(2), "v2 boot-1 0.0",
                "v2 boot-1 zero " + LIFT.meaning(), good + " more"}) {
            for (double reading : new double[] {0.0, 25.0}) {
                Files.writeString(note("lift"), bad);
                staysOff("cannot be read", LIFT, reading, bad);
            }
        }
    }

    @Test
    void row3AMechanismThatTheRunningCodeDidNotHave() throws Exception {
        ran(LIFT, 20.0);
        staysOff("knew nothing", ARM, 0.0, "added or renamed by a deploy");
        assertEquals("keeps", start(LIFT, 20.0));
        Files.delete(note("arm"));
        assertEquals("off", start(ARM, 0.0), "its note is gone");
    }

    @Test
    void row4TheRobotIsTurnedOn() throws Exception {
        Files.writeString(folder.resolve("log"), "the file of another program");
        assertEquals("sets the start", start(ARM, 0.0));
        BootSeed.bootId = () -> "boot-2";
        assertEquals("sets the start", start(ARM, 1.9), "an old note that outlived the power means nothing");
        BootSeed.bootId = () -> "boot-3";
        BootSeed.startOver();
        for (BootSeed.Zero zero : new BootSeed.Zero[] {ARM, LIFT}) {
            BootSeed.askIfTurnedOn(zero.mechanism(), 0.0, () -> true);
            assertTrue(BootSeed.isFreshPowerCycle(zero, 0.0), "all mechanisms of one start: " + zero.mechanism());
        }
    }

    /** The lift may be up: its zero was lost before the roboRIO restarted, or its first position is not there yet. */
    @Test
    void row4bASparkThatDoesNotReportAPowerUp() {
        for (BootSeed.Zero zero : new BootSeed.Zero[] {ARM, LIFT}) {
            BootSeed.bootId = () -> "boot-" + zero.mechanism();
            assertEquals("off", start(zero, 0.0, false), zero.mechanism());
            assertTrue(BootSeed.whyOff(zero.mechanism()).contains("does not report"), BootSeed.whyOff(zero.mechanism()));
            assertEquals("off", start(zero, 0.0, true), "a deploy does not repair that");
        }
        BootSeed.bootId = () -> "boot-2";
        BootSeed.startOver();
        assertFalse(BootSeed.isFreshPowerCycle(LIFT, 0.0), "an IO class that does not ask");
        assertTrue(BootSeed.gaveNoPosition("Lift"));
        BootSeed.bootId = () -> "boot-3";
        BootSeed.startOver();
        BootSeed.askIfTurnedOn("Lift", 0.0, () -> true);
        assertFalse(BootSeed.isFreshPowerCycle(ARM, 0.0), "the answer of the lift says nothing about the arm");
        BootSeed.bootId = () -> "boot-4";
        assertEquals("sets the start", start(BootSeed.talonFX("Arm", 16, false, -60.0, 6.0, 2.0, "deg"), 0.0, false), "a TalonFX is not asked");
        BootSeed.bootId = () -> "boot-5";
        assertEquals("keeps", start(ARM, -60.0, false), "row 5a");
        assertEquals("keeps", start(ARM, 0.5 - 60.0, false), "a deploy");
    }

    @Test
    void aSparkIsAskedUntilItsReportArrives() {
        assertTrue(HAL.initialize(500, 0));
        int[] calls = {0};
        BootSeed.askIfTurnedOn("Lift", 5.0, () -> ++calls[0] == 4);
        assertEquals(4, calls[0]);
        assertTrue(BootSeed.isFreshPowerCycle(LIFT, 0.0));
        BootSeed.startOver(); // now there is a note
        BootSeed.askIfTurnedOn("Lift", 5.0, () -> ++calls[0] == 0);
        assertEquals(4, calls[0], "a deploy does not wait for it");
    }

    /** The first voltage can arrive before the first position, and until then REVLib says 0. */
    @Test
    void aZeroThatIsNotAReadingYet() {
        assertTrue(HAL.initialize(500, 0));
        int[] calls = {0};
        assertEquals(25.0, BootSeed.firstPosition(5.0, () -> ++calls[0] < 4 ? 0.0 : 25.0, () -> true), "a late position");
        assertEquals(-25.0, BootSeed.firstPosition(5.0, () -> -25.0, () -> true));
        assertEquals(0.0, BootSeed.firstPosition(0.05, () -> 0.0, () -> true), "it does stand at 0");
        assertEquals(Double.NaN, BootSeed.firstPosition(0.05, () -> 0.0, () -> false), "no position came");
        assertEquals(Double.NaN, BootSeed.firstPosition(0.05, () -> 25.0, () -> false), "an old position");
        calls[0] = 0;
        assertEquals(25.0, BootSeed.firstPosition(5.0, () -> 25.0, () -> ++calls[0] == 4), "one error is not the end");
    }

    /** A TalonFX starts to count at the angle of its rotor. With 60:1 that is up to 6 degrees of the arm. */
    @Test
    void row4ATalonFxDoesNotStartAtZero() {
        BootSeed.Zero kraken = BootSeed.talonFX("Arm", 16, false, -60.0, 6.0, 2.0, "deg");
        assertEquals("sets the start", start(kraken, 5.9));
        BootSeed.bootId = () -> "boot-2";
        assertEquals("sets the start", start(kraken, -5.9));
        BootSeed.bootId = () -> "boot-3";
        assertEquals("off", start(kraken, 9.0));
        BootSeed.bootId = () -> "boot-4";
        assertEquals("off", start(ARM, 5.9), "a SPARK does start at 0");
        BootSeed.bootId = () -> "boot-5";
        assertEquals("sets the start", start(BootSeed.talonFX("Arm", 16, false, -60.0, -6.0, 2.0, "deg"), 5.9), "counted the other way");
    }

    @Test
    void row5OnlyTheRoboRioRestarts() {
        ran(LIFT, 20.0);
        BootSeed.bootId = () -> "boot-2";
        staysOff("Only the roboRIO", LIFT, 20.0, "");
    }

    @Test
    void row5AtRestOnAStartThatIsNotZero() {
        BootSeed.Zero kraken = BootSeed.talonFX("Arm", 16, false, -60.0, 6.0, 2.0, "deg");
        int boot = 2;
        for (BootSeed.Zero arm : new BootSeed.Zero[] {ARM, kraken}) {
            for (double reading : new double[] {-60.0, -58.1, -61.9}) {
                String id = "boot-" + boot++;
                BootSeed.bootId = () -> id;
                assertEquals("keeps", start(arm, reading), arm.controller() + " at " + reading);
                assertEquals("keeps", start(arm, reading), "and the deploy after that");
            }
            for (double reading : new double[] {-57.9, -62.1, 60.0}) {
                String id = "boot-" + boot++;
                BootSeed.bootId = () -> id;
                staysOff("Only the roboRIO", arm, reading, arm.controller() + " at " + reading);
            }
        }
    }

    /** Then a count of about 0 is a power-up, as in row 4, and nothing changes. */
    @Test
    void row5AStartThatReadsLikeAPowerUp() {
        BootSeed.Zero nearZero = BootSeed.talonFX("Arm", 16, false, -5.0, 6.0, 2.0, "deg");
        assertEquals("sets the start", start(nearZero, -5.0));
    }

    @Test
    void row6ALostZeroStaysLost() {
        for (double reading : new double[] {0.0, 30.0}) {
            BootSeed.bootId = () -> "boot-" + reading;
            ran(LIFT, 30.0);
            BootSeed.remember("lift", Double.NaN, true);
            staysOff("was lost", LIFT, reading, "");
            assertEquals("off", start(LIFT, reading), "nor does the deploy after that find it");
            BootSeed.remember("lift", 0.0, false); // a sensor set the zero again
            assertEquals("keeps", start(LIFT, 0.0));
        }
        BootSeed.remember("lift", Double.NaN, true);
        BootSeed.bootId = () -> "the robot was off and on";
        assertEquals("sets the start", start(LIFT, 0.0));
    }

    /** The first thing that every team does: type its own numbers, and deploy. */
    @Test
    void row7TheConstantsWereChanged() {
        BootSeed.Zero before = BootSeed.spark("Arm", 16, false, 0.0, 6.0, 2.0, "deg");
        for (BootSeed.Zero after : new BootSeed.Zero[] {
                BootSeed.spark("Arm", 16, false, -60.0, 6.0, 2.0, "deg"),
                BootSeed.spark("Arm", 16, false, 0.0, 9.0, 2.0, "deg"),
                BootSeed.spark("Arm", 16, true, 0.0, 6.0, 2.0, "deg"),
                BootSeed.spark("Arm", 17, false, 0.0, 6.0, 2.0, "deg"),
                BootSeed.talonFX("Arm", 16, false, 0.0, 6.0, 2.0, "deg")}) {
            for (double at : new double[] {0.0, 40.0}) {
                BootSeed.bootId = () -> after.meaning() + at;
                ran(before, at);
                staysOff("was changed", after, at, after + " at " + at);
                assertEquals("off", start(before, at), "typing the old number again does not help");
            }
        }
    }

    @Test
    void row8TheControllerLostPowerWhileNoCodeRan() {
        for (BootSeed.Zero zero : new BootSeed.Zero[] {ARM, LIFT}) {
            BootSeed.bootId = () -> "boot-" + zero.mechanism();
            ran(zero, 1.0, 30.0);
            staysOff("did not stand here", zero, 0.0, zero.mechanism());
        }
        // A Kraken turret: 18 degrees per turn of the motor, so it can stand near 0 and still be wrong.
        BootSeed.Zero turret = BootSeed.talonFX("Turret", 17, false, 0.0, 18.0, 2.0, "deg");
        BootSeed.bootId = () -> "boot-t";
        ran(turret, 15.0);
        assertEquals("off", start(turret, 3.0));
    }

    @Test
    void row9ADeployNearZero() {
        ran(ARM, 30.0, 0.5);
        assertEquals("keeps", start(ARM, 0.5), "it stands at 0 degrees, and that is not its start angle");
        BootSeed.remember("arm", 3.5, false);
        assertEquals("keeps", start(ARM, 0.5), "it sank a little while no code ran");
        assertEquals("keeps", start(ARM, 0.0), "and a little more");
        BootSeed.remember("arm", 5.0, false);
        assertEquals("off", start(ARM, 0.5), "too much for that");
        BootSeed.Zero turret = BootSeed.talonFX("Turret", 17, false, 0.0, 18.0, 2.0, "deg");
        BootSeed.bootId = () -> "boot-t";
        ran(turret, 23.0);
        assertEquals("keeps", start(turret, 19.5), "for a TalonFX, near 0 reaches one turn of the motor farther");
    }

    @Test
    void row10ADeployAnywhereElse() {
        ran(ARM);
        assertEquals("keeps", start(ARM, -60.0), "at its start");
        BootSeed.remember("arm", 40.0, false);
        assertEquals("keeps", start(ARM, 25.0), "it sank while no code ran");
        BootSeed.remember("arm", 0.0, false);
        assertEquals("keeps", start(ARM, 25.0), "somebody lifted it");
    }

    /** Somebody copied the arm, and forgot to change its name. */
    @Test
    void twoMechanismsWithOneName() {
        assertTrue(HAL.initialize(500, 0));
        BootSeed.Zero copy = BootSeed.spark("arm", 40, false, 0.0, 6.0, 2.0, "deg");
        BootSeed.Zero corrected = BootSeed.spark("Arm2", 40, false, 0.0, 6.0, 2.0, "deg");
        for (BootSeed.Zero[] order : new BootSeed.Zero[][] {{ARM, copy}, {copy, ARM}}) {
            String what = "first the one with CAN ID " + order[0].canId();
            BootSeed.bootId = () -> "boot-" + order[0].canId();
            ran(ARM, 30.0);
            BootSeed.startOver(); // the deploy with the copy
            for (BootSeed.Zero zero : order) {
                assertFalse(BootSeed.isFreshPowerCycle(zero, zero == ARM ? 30.0 : 0.0), what);
            }
            assertTrue(BootSeed.gaveNoPosition("Arm"), what);
            assertTrue(BootSeed.whyOff("Arm").contains("two mechanisms use the name"), BootSeed.whyOff("Arm"));
            assertTrue(CONSOLE.get(CONSOLE.size() - 1).contains("two mechanisms use the name"), CONSOLE.toString());
            ZeroWatch watch = new ZeroWatch("arm");
            watch.update(true, false, true, 30.0, 0.0, 180.0, 1.0);
            assertTrue(watch.isLost(), what);
            SmartDashboard.updateValues();
            String[] alerts = SmartDashboard.getEntry("Alerts/errors").getStringArray(new String[0]);
            assertTrue(Arrays.stream(alerts).anyMatch(a -> a.contains("Two mechanisms use the name \"arm\"")),
                Arrays.toString(alerts));
            assertFalse(Arrays.stream(alerts).anyMatch(a -> a.contains("off and on")), Arrays.toString(alerts));
            watch.zeroed(); // a limit switch does not repair the name either
            watch.update(true, false, true, 30.0, 0.0, 180.0, 1.02);
            assertTrue(watch.isLost(), what);
            watch.zeroed(); // takes the alert away

            assertEquals("keeps", start(ARM, 30.0), "the name is corrected, " + what);
            staysOff("knew nothing", corrected, 0.0, "nobody has said yet where the copy is");

            BootSeed.remember("arm2", 0.0, true);
            start(ARM, 30.0);
            BootSeed.remember("arm", Double.NaN, true); // it lost its zero before the copy came
            BootSeed.startOver();
            for (BootSeed.Zero zero : order) {
                BootSeed.isFreshPowerCycle(zero, zero == ARM ? 30.0 : 0.0);
            }
            staysOff("was lost", ARM, 30.0, "the wrong name must not hide that, " + what);
        }
    }

    /** Somebody copied the arm, and forgot one of the two names. A lost zero would then be written down for the wrong one. */
    @Test
    void aZeroWatchWithAWrongName() {
        assertTrue(HAL.initialize(500, 0));
        ran(ARM, 30.0);
        ZeroWatch renamed = new ZeroWatch("Arm2");
        renamed.zeroed(); // a limit switch does not repair the name
        renamed.update(true, false, false, 30.0, 0.0, 180.0, 1.0);
        assertTrue(renamed.isLost(), "no motor is called Arm2");
        SmartDashboard.updateValues();
        String[] alerts = SmartDashboard.getEntry("Alerts/errors").getStringArray(new String[0]);
        assertTrue(Arrays.stream(alerts).anyMatch(a -> a.contains("The arm2") && a.contains("another name")),
            Arrays.toString(alerts));

        BootSeed.startOver();
        BootSeed.isFreshPowerCycle(ARM, 30.0);
        BootSeed.isFreshPowerCycle(BootSeed.spark("Arm2", 40, false, 0.0, 6.0, 2.0, "deg"), 0.0);
        for (ZeroWatch watch : new ZeroWatch[] {new ZeroWatch("Arm"), new ZeroWatch("arm")}) {
            watch.update(true, false, false, 30.0, 0.0, 180.0, 1.0);
            assertTrue(watch.isLost(), "the arm and its copy both watch the arm");
        }
    }

    /** An IO class that leaves out gaveNoPosition, or asks with the name of another mechanism, says "all is well". */
    @Test
    void aRefusedZeroStaysOffWhateverTheIoClassSays() {
        assertTrue(HAL.initialize(500, 0));
        ran(LIFT, 30.0);
        BootSeed.remember("lift", Double.NaN, true);
        assertEquals("off", start(LIFT, 30.0));
        ZeroWatch watch = new ZeroWatch("Lift");
        watch.update(true, false, false, 30.0, 0.0, 40.0, 1.0);
        assertTrue(watch.isLost());
        watch.zeroed();
        watch.update(true, false, false, 0.0, 0.0, 40.0, 1.02);
        assertFalse(watch.isLost(), "code that found the hard stop knows better");

        assertEquals("off", start(LIFT, Double.NaN));
        BootSeed.positionIsKnown("Lift"); // an absolute encoder
        watch = new ZeroWatch("Lift");
        watch.update(true, false, false, 30.0, 0.0, 40.0, 1.0);
        assertFalse(watch.isLost(), "and so does an absolute encoder");
        BootSeed.isFreshPowerCycle(BootSeed.spark("Lift", 40, false, 0.0, 0.2, 0.5, "in"), 0.0);
        BootSeed.positionIsKnown("Lift");
        assertTrue(BootSeed.gaveNoPosition("Lift"), "but it does not say which of two mechanisms it means");
    }

    /** A power cut in the middle of a write leaves the unfinished file. It must not count as a note. */
    @Test
    void anUnfinishedNoteIsNoNote() throws Exception {
        Files.createDirectories(note("lift").resolve("in the way")); // so the finished note cannot take its place
        BootSeed.isFreshPowerCycle(LIFT, 0.0);
        Files.delete(note("lift").resolve("in the way"));
        Files.delete(note("lift"));
        try (var files = Files.list(folder)) {
            assertEquals(1, files.count(), "the unfinished one");
        }
        assertEquals("sets the start", start(ARM, 0.0), "as after every power-up");
    }

    /** On a full CAN bus a controller can miss the message, and then it counts from another place than the code thinks. */
    @Test
    void aControllerThatDoesNotTakeItsStartPositionStaysOff() {
        assertEquals("sets the start", start(ARM, 0.0));
        int[] calls = {0};
        assertTrue(BootSeed.writeStart("Arm", () -> ++calls[0] == 3), "the third time it takes it");
        assertEquals(3, calls[0]);
        assertFalse(BootSeed.gaveNoPosition("Arm"));
        assertFalse(BootSeed.writeStart("Arm", () -> false));
        assertTrue(BootSeed.gaveNoPosition("Arm"));
        assertTrue(CONSOLE.get(CONSOLE.size() - 1).contains("did not take its start position"), CONSOLE.toString());
        staysOff("was lost", ARM, 0.0, "a deploy does not find it again");
    }

    /** The original had no power while the copy used its name. */
    @Test
    void aLostZeroIsNotForgottenWhenTwoUseOneName() {
        BootSeed.Zero copy = BootSeed.spark("Arm", 40, false, 0.0, 6.0, 2.0, "deg");
        ran(ARM, 0.0);
        BootSeed.startOver();
        BootSeed.isFreshPowerCycle(copy, 0.0);
        BootSeed.isFreshPowerCycle(ARM, Double.NaN);
        assertEquals("off", start(ARM, 0.0));
    }

    /** What a real robot uses: the folder and the boot ID of Linux. */
    @Test
    @EnabledOnOs(OS.LINUX)
    void theFolderAndTheBootIdOfLinux() throws Exception {
        String boot = REAL_BOOT_ID.get();
        assertTrue(boot.matches("[0-9a-f-]{36}"), boot);
        assertEquals(boot, REAL_BOOT_ID.get());
        BootSeed.bootId = REAL_BOOT_ID;
        BootSeed.folder = BootSeed.folderFor(true);
        BootSeed.Zero zero = BootSeed.spark("BootSeedTest", 1, false, 0.0, 1.0, 1.0, "deg");
        Path note = BootSeed.folder.resolve("frc-zero-bootseedtest");
        try {
            Files.writeString(note, "v2 " + boot + " 0.0 " + zero.meaning());
            assertEquals("keeps", start(zero, 0.0), "the note is found");
            BootSeed.remember("BootSeedTest", 1.5, false);
            assertTrue(Files.readString(note).startsWith("v2 " + boot + " 1.5 "), "and written");
        } finally {
            Files.deleteIfExists(note);
        }
    }

    /** The code can stop with an error before its first loop. */
    @Test
    void theStartItselfWritesTheNote() throws Exception {
        assertEquals("sets the start", start(ARM, 0.0));
        assertEquals("v2 boot-1 AWAY " + ARM.meaning(), Files.readString(note("arm")));
        assertEquals("keeps", start(ARM, 0.1 - 60.0));
    }

    /** The lift moves through 0 in every match: only a real change may cost a write. */
    @Test
    void theNoteIsWrittenOnlyWhenItChanges() throws Exception {
        ran(LIFT);
        assertEquals("0.0", Files.readString(note("lift")).split(" ")[2]);
        Files.writeString(note("lift"), "unchanged");
        BootSeed.remember("lift", 0.4, false);
        BootSeed.remember("lift", Double.NaN, false);
        BootSeed.remember("unknown", 0.4, false);
        assertEquals("unchanged", Files.readString(note("lift")));
        BootSeed.remember("lift", 0.6, false);
        assertEquals("0.6", Files.readString(note("lift")).split(" ")[2]);
        BootSeed.remember("lift", 1.6, false);
        assertEquals("AWAY", Files.readString(note("lift")).split(" ")[2]);
        Files.writeString(note("lift"), "unchanged");
        BootSeed.remember("lift", 38.0, false);
        assertEquals("unchanged", Files.readString(note("lift")));
    }

    /** A controller without power can read 0. The note must not say that the lift stood there. */
    @Test
    void aSilentControllerDoesNotChangeTheNote() {
        assertTrue(HAL.initialize(500, 0));
        ran(LIFT, 30.0);
        ZeroWatch watch = new ZeroWatch("lift");
        watch.update(true, false, false, 30.0, 0.0, 40.0, 1.00);
        watch.update(false, false, false, 0.0, 0.0, 40.0, 1.02);
        staysOff("did not stand here", LIFT, 0.0, "it has power again after the deploy");
    }

    @Test
    void anOldNoteDoesNotStayWhenTheNewOneCannotBeWritten() throws Exception {
        ran(LIFT);
        BootSeed.bootId = () -> ""; // not a Linux computer
        CONSOLE.clear();
        BootSeed.remember("lift", 38.0, false);
        assertFalse(Files.exists(note("lift")));
        assertTrue(CONSOLE.toString().contains("Could not write"), CONSOLE.toString());
    }

    @Test
    void onlyARealRobotKeepsNotes() {
        assertEquals(Path.of("/tmp"), BootSeed.folderFor(true));
        assertNull(BootSeed.folderFor(false));
        BootSeed.folder = null;
        assertEquals("sets the start", start(ARM, 0.0));
        assertEquals("keeps", start(ARM, 45.0), "a simulation builds its robot again");
        BootSeed.remember("arm", 1.0, false);
    }
    /**
     * As on a robot: AdvantageKit's Logger.start() puts its own clock behind Timer.getTimestamp(),
     * and that one stands still while the robot is being built. A SPARK that is not there must
     * not stop the robot code for good. (The logger itself refuses to start outside a robot.)
     */
    @Test
    void theWaitForASilentMotorEnds() {
        assertTrue(HAL.initialize(500, 0));
        RobotController.setTimeSource(() -> 1_000_000L);
        try {
            assertTimeoutPreemptively(Duration.ofSeconds(5), () -> assertFalse(BootSeed.within(0.2, () -> false)));
            assertEquals(1.0, Timer.getTimestamp(), "this test needs the clock that stands still");
            assertTrue(BootSeed.within(0.2, () -> true));
            double answersAt = Timer.getFPGATimestamp() + 0.1;
            assertTrue(BootSeed.within(2.0, () -> Timer.getFPGATimestamp() > answersAt));
        } finally {
            RobotController.setTimeSource(RobotController::getFPGATime);
        }
    }
}
