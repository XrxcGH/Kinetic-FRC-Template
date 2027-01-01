package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.SwerveConstants.ModuleConfig;
import frc.robot.hardware.SwerveCalibration.Applied;
import frc.robot.hardware.SwerveCalibration.Corner;
import frc.robot.hardware.SwerveCalibration.Loaded;
import frc.robot.hardware.SwerveCalibration.Measured;
import frc.robot.hardware.SwerveCalibration.Routine;
import frc.robot.hardware.SwerveCalibration.Routine.Action;
import frc.robot.hardware.SwerveCalibration.Routine.Reading;
import frc.robot.hardware.SwerveCalibration.Source;
import frc.robot.hardware.SwerveCalibration.Status;
import frc.robot.hardware.SwerveCalibration.Stored;

/**
 * Swerve calibration: where each offset and
 * inversion comes from, the file, the arithmetic of each step, the routine, the
 * gate, and the cross-checks. A real robot refuses to drive a module with any
 * value missing; {@code SwerveUnitTest} checks that a refused module commands
 * nothing.
 */
class SwerveCalibrationTest {

    private static final ModuleConfig[] AUTO = {
        new ModuleConfig(2, 3, 4), new ModuleConfig(5, 6, 7), new ModuleConfig(8, 9, 10), new ModuleConfig(11, 12, 13)};

    private static Stored file(String driveFamily, String steerFamily, Map<Corner, Measured> modules) {
        return new Stored("2026-12-20T18:00:00Z", "abc1234", "KRAKEN_X60", driveFamily, "KRAKEN_X60", steerFamily,
            modules);
    }

    private static Map<Corner, Measured> allFour(boolean steerInverted) {
        Map<Corner, Measured> m = new EnumMap<>(Corner.class);
        m.put(Corner.FRONT_LEFT, new Measured(0.1234, false, steerInverted));
        m.put(Corner.FRONT_RIGHT, new Measured(-0.25, false, steerInverted));
        m.put(Corner.BACK_LEFT, new Measured(0.4999, false, steerInverted));
        m.put(Corner.BACK_RIGHT, new Measured(-0.5, false, steerInverted));
        return m;
    }

    private static Status status(boolean enforced, ModuleConfig[] typed, Loaded loaded, String driveFamily) {
        return SwerveCalibration.resolveAll(enforced, typed, loaded, driveFamily, "TALONFX", "SDS_MK4I", Boolean.TRUE);
    }

    // ------------------------------------------------------------------
    // Where each value comes from
    // ------------------------------------------------------------------

    @Test
    void everyCornerFindsItsModule() {
        for (Corner c : Corner.values()) {
            assertEquals(c, Corner.of(c.config()));
        }
    }

    @Test
    void aMissingFileMeansUncalibratedAndARealRobotRefusesToDrive() {
        Loaded loaded = SwerveCalibration.load(Path.of("build", "no-such-dir", SwerveCalibration.FILE_NAME));
        assertNull(loaded.stored());
        Status s = status(true, AUTO, loaded, "TALONFX");
        for (Corner c : Corner.values()) {
            assertTrue(s.refuses(c), c + " must refuse");
            assertFalse(s.module(c).complete());
            assertEquals(Source.MISSING, s.module(c).offsetSource());
        }
        String refusal = s.refusal();
        assertTrue(refusal.startsWith("Swerve will not drive. FRONT_LEFT has no encoder offset, drive inversion, or "
            + "steer inversion."), refusal);
        assertTrue(refusal.contains("Run " + SwerveCalibration.ROUTINE), refusal);
        assertTrue(refusal.contains("No swerve calibration file at"), refusal);

        // Simulation and replay ignore it: nothing is refused.
        Status sim = status(false, AUTO, loaded, "TALONFX");
        assertFalse(sim.refusesAny());
        assertEquals("", sim.refusal());
    }

    @Test
    void theAlertNamesTheOneValueThatIsMissing() {
        ModuleConfig[] typed = AUTO.clone();
        typed[Corner.BACK_RIGHT.ordinal()] = new ModuleConfig(11, 12, 13, Double.NaN, true, true, "TALONFX");
        Map<Corner, Measured> three = allFour(true);
        three.remove(Corner.BACK_RIGHT);
        Status s = status(true, typed, new Loaded(file("TALONFX", "TALONFX", three), ""), "TALONFX");
        assertFalse(s.refuses(Corner.FRONT_LEFT));
        assertTrue(s.refuses(Corner.BACK_RIGHT));
        assertEquals("Swerve will not drive. BACK_RIGHT has no encoder offset. Run " + SwerveCalibration.ROUTINE
            + ", or type the values in SwerveConstants.", s.refusal());
    }

    @Test
    void aCorruptFileIsTreatedAsMissingAndRaisesTheAlert() throws Exception {
        Path dir = Files.createTempDirectory("swervecal");
        Path f = SwerveCalibration.file(dir);
        Files.createDirectories(f.getParent());
        Files.writeString(f, "{\"format\": 1, \"modules\": {\"FRONT_LEFT\": {\"offsetRotations\": 0.1,");
        Loaded loaded = SwerveCalibration.load(f);
        assertNull(loaded.stored());
        assertTrue(loaded.problem().contains("could not be read"), loaded.problem());
        Status s = status(true, AUTO, loaded, "TALONFX");
        assertTrue(s.refusesAny());
        assertTrue(s.refusal().contains("could not be read"), s.refusal());

        // Well-formed but wrong in a value: also refused as a whole.
        for (String bad : List.of(
                "{\"format\": 2, \"driveFamily\": \"TALONFX\", \"steerFamily\": \"TALONFX\", \"modules\": {}}",
                "{\"format\": 1, \"driveFamily\": \"TALONFX\", \"steerFamily\": \"TALONFX\", \"modules\": "
                    + "{\"FRONT_LEFT\": {\"offsetRotations\": 0.7, \"driveInverted\": false, \"turnInverted\": true}}}",
                "{\"format\": 1, \"driveFamily\": \"TALONFX\", \"steerFamily\": \"TALONFX\", \"modules\": "
                    + "{\"MIDDLE\": {\"offsetRotations\": 0.1, \"driveInverted\": false, \"turnInverted\": true}}}",
                "{\"format\": 1, \"driveFamily\": \"TALONFX\", \"steerFamily\": \"TALONFX\", \"modules\": "
                    + "{\"FRONT_LEFT\": {\"offsetRotations\": 0.1, \"driveInverted\": \"no\", \"turnInverted\": true}}}",
                "{\"format\": 1, \"steerFamily\": \"TALONFX\", \"modules\": {}}")) {
            assertThrows(IllegalArgumentException.class, () -> SwerveCalibration.parse(bad), bad);
        }
    }

    @Test
    void theFileRoundTrips() throws Exception {
        Stored s = file("TALONFX", "TALONFX", allFour(true));
        Stored back = SwerveCalibration.parse(SwerveCalibration.toJson(s));
        assertEquals(s, back);

        Path dir = Files.createTempDirectory("swervecal");
        Path f = SwerveCalibration.file(dir);
        assertEquals("", SwerveCalibration.write(f, s), "write must succeed, creating calibration/");
        Loaded loaded = SwerveCalibration.load(f);
        assertEquals("", loaded.problem());
        assertEquals(s, loaded.stored());

        // A module that was not measured is simply absent.
        Map<Corner, Measured> two = allFour(true);
        two.remove(Corner.BACK_LEFT);
        two.remove(Corner.BACK_RIGHT);
        Stored partial = file("SPARK", "SPARK", two);
        assertEquals(partial, SwerveCalibration.parse(SwerveCalibration.toJson(partial)));
        Stored none = file("SPARK", "SPARK", new EnumMap<>(Corner.class));
        assertEquals(none, SwerveCalibration.parse(SwerveCalibration.toJson(none)));
    }

    @Test
    void aTypedOffsetOrInversionWinsOverTheFile() {
        ModuleConfig[] typed = AUTO.clone();
        typed[0] = new ModuleConfig(2, 3, 4, 0.3, null, Boolean.FALSE, "TALONFX");
        Status s = status(true, typed, new Loaded(file("TALONFX", "TALONFX", allFour(true)), ""), "TALONFX");
        Applied fl = s.module(Corner.FRONT_LEFT);
        assertEquals(0.3, fl.offsetRotations());
        assertEquals(Source.TYPED, fl.offsetSource());
        assertEquals(Boolean.FALSE, fl.driveInverted());
        assertEquals(Source.FILE, fl.driveSource(), "the drive inversion was not typed, so the file supplies it");
        assertEquals(Boolean.FALSE, fl.turnInverted(), "typed false beats the measured true");
        assertEquals(Source.TYPED, fl.turnSource());
        assertEquals("offset 0.3000 typed, driveInverted false measured, turnInverted false typed", fl.describe());
        assertFalse(s.refusesAny());

        // A typed value that disagrees with the preset is the team's choice: no warning for that.
        assertFalse(s.warning().contains("usually"), s.warning());
    }

    /** The robot drives with old numbers then, so the alert must come back at every start of the code. */
    @Test
    void typedNumbersThatDifferFromTheStoredOnesAreNamed() {
        Loaded stored = new Loaded(file("TALONFX", "TALONFX", allFour(true)), "");
        ModuleConfig[] typed = AUTO.clone();
        typed[0] = new ModuleConfig(2, 3, 4, 0.1234, false, true, "TALONFX");
        typed[1] = new ModuleConfig(5, 6, 7, -0.245);
        typed[3] = new ModuleConfig(11, 12, 13, 0.4999); // -0.5 is the same direction
        assertEquals("", status(true, typed, stored, "TALONFX").warning(), "they agree");

        ModuleConfig[] others = {new ModuleConfig(2, 3, 4, 0.14), new ModuleConfig(2, 3, 4, 0.1234, true, true, "TALONFX"),
            new ModuleConfig(2, 3, 4, 0.1234, false, false, "TALONFX")};
        for (ModuleConfig other : others) {
            typed[0] = other;
            String warning = status(true, typed, stored, "TALONFX").warning();
            assertTrue(warning.startsWith("The newest swerve calibration is NOT in use for FRONT_LEFT: the numbers typed"), other + warning);
            assertEquals("", status(false, typed, stored, "TALONFX").warning(), "simulation and replay");
        }
        typed[0] = new ModuleConfig(2, 3, 4, 0.1234, true, false, "TALONFX");
        Loaded spark = new Loaded(file("SPARK", "SPARK", allFour(true)), "");
        assertEquals("", status(true, typed, spark, "TALONFX").warning(), "measured with other motors");
    }

    @Test
    void aFileFromTheOtherMotorFamilyKeepsItsOffsetsButNotItsInversions() {
        // Measured with TalonFX modules, loaded with DRIVE_MOTOR = NEO (SPARK drive, SPARK steer).
        Loaded loaded = new Loaded(file("TALONFX", "TALONFX", allFour(true)), "");
        Status s = SwerveCalibration.resolveAll(true, AUTO, loaded, "SPARK", "SPARK", "SDS_MK4I", Boolean.TRUE);
        for (Corner c : Corner.values()) {
            Applied a = s.module(c);
            assertEquals(Source.FILE, a.offsetSource(), c + ": the encoders did not move");
            assertNull(a.driveInverted(), c.name());
            assertNull(a.turnInverted(), c.name());
            assertTrue(s.refuses(c));
        }
        String refusal = s.refusal();
        assertTrue(refusal.contains("FRONT_LEFT has no drive inversion or steer inversion (measured with TALONFX "
            + "drive motors, and SPARK are fitted; measured with TALONFX steer motors, and SPARK are fitted)."),
            refusal);
    }

    @Test
    void aTypedInversionForTheOtherMotorFamilyIsMissingNotUsed() {
        // Pinned on Krakens, then DRIVE_MOTOR = NEO: the typed inversions belong
        // to the TalonFX family and must not drive SPARKs. The file (measured on
        // SPARKs) does not stand in for them either: a typed value is never
        // overruled by the file.
        ModuleConfig[] typed = AUTO.clone();
        typed[0] = new ModuleConfig(2, 3, 4, 0.1234, false, true, "TALONFX");
        Loaded spark = new Loaded(file("SPARK", "SPARK", allFour(true)), "");
        Status s = SwerveCalibration.resolveAll(true, typed, spark, "SPARK", "SPARK", "SDS_MK4I", Boolean.TRUE);
        Applied fl = s.module(Corner.FRONT_LEFT);
        assertEquals(Source.TYPED, fl.offsetSource(), "the offset does not depend on the motors");
        assertNull(fl.driveInverted());
        assertNull(fl.turnInverted());
        assertTrue(s.refuses(Corner.FRONT_LEFT));
        assertTrue(s.refusal().contains("FRONT_LEFT has no drive inversion or steer inversion (the inversions typed "
            + "in SwerveConstants.FRONT_LEFT are for TALONFX motors, and SPARK are fitted; measure them again, "
            + "paste the new lines over the typed ones, and deploy)."),
            s.refusal());

        // A typed inversion with no family is not trusted either.
        typed[0] = new ModuleConfig(2, 3, 4, 0.1234, false, true, null);
        Status none = status(true, typed, new Loaded(null, ""), "TALONFX");
        assertTrue(none.refuses(Corner.FRONT_LEFT));
        assertTrue(none.refusal().contains("name no motor family"), none.refusal());

        // The matching family applies, and an offset-only pin needs no family.
        typed[0] = new ModuleConfig(2, 3, 4, 0.1234, false, true, "TALONFX");
        assertFalse(status(true, typed, new Loaded(null, ""), "TALONFX").refuses(Corner.FRONT_LEFT));
        typed[0] = new ModuleConfig(2, 3, 4, 0.1234);
        Status offsetOnly = status(true, typed, new Loaded(file("TALONFX", "TALONFX", allFour(true)), ""), "TALONFX");
        assertEquals(Source.TYPED, offsetOnly.module(Corner.FRONT_LEFT).offsetSource());
        assertEquals(Source.FILE, offsetOnly.module(Corner.FRONT_LEFT).turnSource());
        assertFalse(offsetOnly.refuses(Corner.FRONT_LEFT));
    }

    // ------------------------------------------------------------------
    // The arithmetic
    // ------------------------------------------------------------------

    @Test
    void offsetsWrapToMinusHalfUpToHalf() {
        assertEquals(-0.5, SwerveCalibration.wrap(0.5));
        assertEquals(-0.5, SwerveCalibration.wrap(-0.5));
        assertEquals(0.25, SwerveCalibration.wrap(1.25), 1e-12);
        assertEquals(-0.25, SwerveCalibration.wrap(0.75), 1e-12);
        assertEquals(0.4999, SwerveCalibration.wrap(-0.5001), 1e-12);
        assertEquals(0.0, SwerveCalibration.wrap(3.0));
        assertEquals("0.0000", SwerveCalibration.fmt(SwerveCalibration.offsetFromRaw(0.0)), "no -0 in a paste line");

        // offset = -raw: a wheel reading 0.2 forward gets -0.2, so it then reads 0.
        assertEquals(-0.2, SwerveCalibration.offsetFromRaw(0.2), 1e-12);
        assertEquals(0.3, SwerveCalibration.offsetFromRaw(0.7), 1e-12);
        assertEquals(-0.5, SwerveCalibration.offsetFromRaw(0.5), 1e-12);
        assertTrue(Double.isNaN(SwerveCalibration.offsetFromRaw(Double.NaN)));
        for (double raw = -2.0; raw <= 2.0; raw += 0.0625) {
            double off = SwerveCalibration.offsetFromRaw(raw);
            assertTrue(off >= -0.5 && off < 0.5, "offset " + off + " for raw " + raw);
            assertEquals(0.0, SwerveCalibration.wrap(raw + off), 1e-12, "a forward wheel then reads 0");
        }
    }

    @Test
    void theSteerStepComparesTheMotorWithTheEncoder() {
        assertEquals(Boolean.FALSE, SwerveCalibration.steerInverted(0.25, 0.25), "same direction: not inverted");
        assertEquals(Boolean.TRUE, SwerveCalibration.steerInverted(0.25, -0.25), "opposite: inverted");
        assertEquals(Boolean.TRUE, SwerveCalibration.steerInverted(-0.25, 0.25));
        // The encoder delta wraps: 0.45 -> -0.30 is +0.25, not -0.75.
        assertEquals(Boolean.FALSE, SwerveCalibration.steerInverted(-0.30 - 0.45, 0.25));
        assertNull(SwerveCalibration.steerInverted(0.01, 0.25), "the encoder barely moved");
        assertNull(SwerveCalibration.steerInverted(0.25, 0.01), "the motor barely moved");
        assertNull(SwerveCalibration.steerInverted(Double.NaN, 0.25));
    }

    @Test
    void theDriveStepInvertsAMotorWhosePositionWentDown() {
        assertEquals(Boolean.TRUE, SwerveCalibration.driveInverted(-0.9));
        assertEquals(Boolean.FALSE, SwerveCalibration.driveInverted(0.9));
        assertNull(SwerveCalibration.driveInverted(0.04));
        assertNull(SwerveCalibration.driveInverted(Double.NaN));
    }

    @Test
    void thePasteLineIsTheJavaToPaste() {
        assertEquals("public static final ModuleConfig FRONT_LEFT = new ModuleConfig(2, 3, 4, 0.1234, false, true, \"TALONFX\");",
            SwerveCalibration.pasteLine(Corner.FRONT_LEFT, AUTO[0], new Measured(0.1234, false, true), "TALONFX"));
    }

    // ------------------------------------------------------------------
    // The routine
    // ------------------------------------------------------------------

    private static Reading[] same(double abs, double steer, double drive) {
        return new Reading[] {new Reading(abs, steer, drive), new Reading(abs, steer, drive),
            new Reading(abs, steer, drive), new Reading(abs, steer, drive)};
    }

    /** The TURN step: one wheel at a time goes from its {@code before} to its {@code after} reading. */
    private static void turnOneByOne(Routine r, Reading[] before, Reading[] after) {
        Reading[] now = before.clone();
        for (int i = 0; i < 4; i++) {
            assertEquals(Routine.Step.TURN, r.step());
            now[i] = after[i];
            assertEquals(Action.NONE, r.update(null, true, false, now.clone()));
        }
    }

    /** A whole run from "forward" readings of (0.2, 0, 0); returns why each module was not measured. */
    private static List<String> run(Reading[] turned, Reading[] straight, Reading[] pushed) {
        Routine r = new Routine();
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        turnOneByOne(r, same(0.2, 0.0, 0.0), turned);
        r.update(null, true, false, straight);
        assertEquals(Action.FINISH, r.update(null, true, false, pushed));
        assertEquals(4, r.result().measured().size() + r.result().notMeasured().size());
        return r.result().notMeasured();
    }

    @Test
    void aWheelThatIsNotStraightDuringThePushStoresNothing() {
        // Both left wheels were turned on by another quarter turn instead of back,
        // so they roll backward when the robot is pushed forward.
        Reading[] straight = {new Reading(0.7, 0.5, 0.0), new Reading(0.2, 0.0, 0.0),
            new Reading(0.7, 0.5, 0.0), new Reading(0.2, 0.0, 0.0)};
        Reading[] pushed = {new Reading(0.7, 0.5, -0.9), new Reading(0.2, 0.0, 0.9),
            new Reading(0.7, 0.5, -0.9), new Reading(0.2, 0.0, 0.9)};
        List<String> why = run(same(0.45, 0.25, 0.0), straight, pushed);
        assertEquals(2, why.size(), why.toString());
        assertTrue(why.get(0).startsWith("FRONT_LEFT was not measured (the wheel was 180 degrees away"), why.get(0));
        assertTrue(why.get(1).startsWith("BACK_LEFT was not measured (the wheel was 180 degrees away"), why.get(1));

        // A wheel that swung round during the push, and one that is only 5 degrees off.
        Reading[] swung = {new Reading(0.3, 0.1, 0.9), new Reading(0.214, 0.014, 0.9),
            new Reading(0.2, 0.0, 0.9), new Reading(0.2, 0.0, 0.9)};
        why = run(same(0.45, 0.25, 0.0), same(0.2, 0.0, 0.0), swung);
        assertEquals(1, why.size(), why.toString());
        assertTrue(why.get(0).startsWith("FRONT_LEFT was not measured (the wheel was 36 degrees away"), why.get(0));
    }

    @Test
    void swappedEncoderOrSteerMotorIdsAreFound() {
        // The encoders of the two front wheels are swapped, so turning one moves the other's reading.
        Routine r = new Routine();
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        Reading still = new Reading(0.2, 0.0, 0.0);
        Reading done = new Reading(0.45, 0.25, 0.0);
        r.update(null, true, false, new Reading[] {new Reading(0.2, 0.25, 0.0), new Reading(0.45, 0.0, 0.0), still, still});
        r.update(null, true, false, new Reading[] {done, done, still, still});
        r.update(null, true, false, new Reading[] {done, done, done, still});
        r.update(null, true, false, same(0.45, 0.25, 0.0));
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        r.update(null, true, false, same(0.2, 0.0, 0.9));
        List<String> why = r.result().notMeasured();
        assertEquals(2, why.size(), why.toString());
        assertTrue(why.get(0).contains("the encoder of FRONT_RIGHT moved instead"), why.get(0));
        assertTrue(why.get(1).contains("the encoder of FRONT_LEFT moved instead"), why.get(1));
    }

    @Test
    void aSteerMotorThatTurnsMuchMoreThanItsEncoderStoresNothing() {
        List<String> why = run(same(0.45, 0.45, 0.0), same(0.2, 0.0, 0.0), same(0.2, 0.0, 0.9));
        assertEquals(4, why.size(), "the motor reads 1.8 times the encoder");
        assertTrue(why.get(0).contains("check TURN_GEAR_RATIO"), why.get(0));
        assertTrue(run(same(0.45, 0.28, 0.0), same(0.2, 0.0, 0.0), same(0.2, 0.0, 0.9)).isEmpty(),
            "12% apart is only a wheel turned by hand");
    }

    @Test
    void theRoutineMeasuresAllFourModules() {
        Routine r = new Routine();
        Reading[] rest = same(0.2, 0.0, 0.0);
        assertEquals(Action.NONE, r.update(null, false, false, rest), "nothing happens until Next");
        assertEquals(Action.ENTER, r.update(null, true, false, rest));
        assertEquals(Routine.Step.POINT_FORWARD, r.step());
        assertEquals(Routine.POINT_FORWARD_PROMPT, r.prompt());

        // Wheels forward: raw 0.2 on every encoder.
        assertEquals(Action.NONE, r.update(null, true, false, rest));
        assertEquals(Routine.Step.TURN, r.step());

        // Quarter turn CCW. FL and FR steer motors agree with the encoder; BL
        // and BR count the other way, so they must be inverted.
        Reading[] turned = {new Reading(0.45, 0.25, 0.0), new Reading(0.45, 0.24, 0.0),
            new Reading(0.45, -0.25, 0.0), new Reading(0.45, -0.26, 0.0)};
        assertEquals(Routine.turnPrompt(Corner.FRONT_LEFT), r.prompt());
        turnOneByOne(r, rest, turned);
        assertEquals(Routine.Step.STRAIGHTEN, r.step());

        // Straighten (the drive motors moved with the steering; that does not count).
        Reading[] straight = same(0.2, 0.0, 0.67);
        assertEquals(Action.NONE, r.update(null, true, false, straight));
        assertEquals(Routine.Step.PUSH, r.step());

        // Push forward 0.3 m: about 0.94 turns of a 4 in wheel. FR and BR count down.
        Reading[] pushed = {new Reading(0.2, 0.0, 0.67 + 0.94), new Reading(0.2, 0.0, 0.67 - 0.94),
            new Reading(0.2, 0.0, 0.67 + 0.94), new Reading(0.2, 0.0, 0.67 - 0.94)};
        assertEquals(Action.FINISH, r.update(null, true, false, pushed));
        assertEquals(Routine.Step.IDLE, r.step());

        Routine.Result res = r.result();
        assertNotNull(res);
        assertTrue(res.notMeasured().isEmpty(), res.notMeasured().toString());
        assertEquals(new Measured(-0.2, false, false), round(res.measured().get(Corner.FRONT_LEFT)));
        assertEquals(new Measured(-0.2, true, false), round(res.measured().get(Corner.FRONT_RIGHT)));
        assertEquals(new Measured(-0.2, false, true), round(res.measured().get(Corner.BACK_LEFT)));
        assertEquals(new Measured(-0.2, true, true), round(res.measured().get(Corner.BACK_RIGHT)));
        assertTrue(r.prompt().startsWith("Swerve calibration finished: 4 of 4 modules measured."), r.prompt());
    }

    @Test
    void anEncoderWithNoReadingIsNotMeasuredRatherThanZeroed() {
        Routine r = new Routine();
        Reading[] start = same(0.123456, 0.0, 0.0);
        start[Corner.FRONT_RIGHT.ordinal()] = new Reading(Double.NaN, 0.0, 0.0);
        r.update(null, true, false, start);
        r.update(null, true, false, start);
        turnOneByOne(r, start, same(0.373456, 0.25, 0.0));
        r.update(null, true, false, same(0.123456, 0.0, 0.0));
        r.update(null, true, false, same(0.123456, 0.0, 0.9));
        Routine.Result res = r.result();
        assertFalse(res.measured().containsKey(Corner.FRONT_RIGHT));
        assertTrue(res.notMeasured().get(0).contains("the encoder gave no reading"), res.notMeasured().get(0));
        // The others are rounded to the four places the file and the paste line hold.
        assertEquals(-0.1235, res.measured().get(Corner.FRONT_LEFT).offsetRotations(), 0.0);
    }

    private static Measured round(Measured m) {
        return new Measured(Math.round(m.offsetRotations() * 1e9) / 1e9, m.driveInverted(), m.turnInverted());
    }

    @Test
    void aModuleThatBarelyMovedStoresNothingAndStaysUncalibrated() {
        Routine r = new Routine();
        r.update(null, true, false, same(0.1, 0.0, 0.0));
        r.update(null, true, false, same(0.1, 0.0, 0.0));
        Reading[] turned = {new Reading(0.35, 0.25, 0.0), new Reading(0.35, 0.25, 0.0),
            new Reading(0.12, 0.02, 0.0), new Reading(0.35, 0.25, 0.0)}; // BACK_LEFT was not turned
        turnOneByOne(r, same(0.1, 0.0, 0.0), turned);
        r.update(null, true, false, same(0.1, 0.0, 0.0));
        r.update(null, true, false, same(0.1, 0.0, 0.9));
        Routine.Result res = r.result();
        assertEquals(3, res.measured().size());
        assertFalse(res.measured().containsKey(Corner.BACK_LEFT));
        assertEquals(1, res.notMeasured().size());
        assertTrue(res.notMeasured().get(0).startsWith("BACK_LEFT was not measured (the steer step saw less than "),
            res.notMeasured().get(0));

        Stored stored = file("TALONFX", "TALONFX", res.measured());
        Status s = status(true, AUTO, new Loaded(SwerveCalibration.parse(SwerveCalibration.toJson(stored)), ""),
            "TALONFX");
        assertTrue(s.refuses(Corner.BACK_LEFT), "nothing stored for it, so it stays uncalibrated");
        assertFalse(s.refuses(Corner.FRONT_LEFT));
    }

    @Test
    void anEncoderThatCountsDownForACounterclockwiseTurnStoresNothing() {
        assertTrue(SwerveCalibration.encoderCountedClockwise(-0.25));
        assertTrue(SwerveCalibration.encoderCountedClockwise(0.45 - 0.70), "wrapped: 0.70 -> 0.45 is down");
        assertFalse(SwerveCalibration.encoderCountedClockwise(0.25));
        assertFalse(SwerveCalibration.encoderCountedClockwise(-0.01), "too small to tell");
        assertFalse(SwerveCalibration.encoderCountedClockwise(Double.NaN));

        Routine r = new Routine();
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        // FRONT_RIGHT's encoder went DOWN by a quarter turn while its steer motor
        // also went down: the motor and sensor agree, so the old rule would have
        // stored "not inverted" and mirrored the module.
        Reading[] turned = {new Reading(0.45, 0.25, 0.0), new Reading(-0.05, -0.25, 0.0),
            new Reading(0.45, 0.25, 0.0), new Reading(0.45, 0.25, 0.0)};
        turnOneByOne(r, same(0.2, 0.0, 0.0), turned);
        r.update(null, true, false, same(0.2, 0.0, 0.0));
        r.update(null, true, false, same(0.2, 0.0, 0.9));
        Routine.Result res = r.result();
        assertEquals(3, res.measured().size());
        assertFalse(res.measured().containsKey(Corner.FRONT_RIGHT));
        assertEquals("FRONT_RIGHT was not measured (" + SwerveCalibration.ENCODER_CLOCKWISE
            + "), so nothing is stored for it.", res.notMeasured().get(0));
    }

    @Test
    void cancellingOrLosingTheGateStopsWithoutAResult() {
        Routine r = new Routine();
        r.update(null, true, false, same(0.1, 0.0, 0.0));
        assertEquals(Action.ABORT, r.update(null, false, true, same(0.1, 0.0, 0.0)));
        assertEquals(Routine.Step.IDLE, r.step());
        assertNull(r.result());
        assertTrue(r.prompt().contains("canceled"), r.prompt());

        r.update(null, true, false, same(0.1, 0.0, 0.0));
        r.update(null, true, false, same(0.1, 0.0, 0.0));
        String enabled = SwerveCalibration.gate(true, true, false, true);
        assertEquals(Action.ABORT, r.update(enabled, false, false, same(0.1, 0.0, 0.0)), "enabling stops it");
        assertNull(r.result());
        assertTrue(r.prompt().contains(enabled), r.prompt());
    }

    @Test
    void theRoutineRefusesToStartWhenEnabledOnAnFmsOrOutsideTestMode() {
        assertNull(SwerveCalibration.gate(true, false, false, true), "disabled, Test, no FMS: allowed");
        String enabled = SwerveCalibration.gate(true, true, false, true);
        String fms = SwerveCalibration.gate(true, false, true, true);
        String teleop = SwerveCalibration.gate(true, false, false, false);
        String sim = SwerveCalibration.gate(false, false, false, true);
        for (String why : new String[] {enabled, fms, teleop, sim}) {
            assertNotNull(why);
            Routine r = new Routine();
            assertEquals(Action.NONE, r.update(why, true, false, same(0.1, 0.0, 0.0)), why);
            assertEquals(Routine.Step.IDLE, r.step());
            assertEquals(why, r.prompt(), "the prompt says why");
        }
        assertTrue(fms.contains("FMS"));
        assertTrue(teleop.contains("Test mode"));
        assertTrue(enabled.contains("disabled"));
        assertTrue(sim.contains("real robot"));
        assertTrue(SwerveCalibration.gate(true, true, true, false).contains("FMS"), "the FMS check comes first");
    }

    // ------------------------------------------------------------------
    // Cross-checks
    // ------------------------------------------------------------------

    @Test
    void aMeasuredSteerInversionThePresetDisagreesWithWarnsButIsStillUsed() {
        Status s = status(true, AUTO, new Loaded(file("TALONFX", "TALONFX", allFour(false)), ""), "TALONFX");
        assertFalse(s.refusesAny(), "the measurement is used");
        assertEquals(Boolean.FALSE, s.module(Corner.FRONT_LEFT).turnInverted());
        assertTrue(s.warning().contains("FRONT_LEFT steer measured not inverted; SDS_MK4I modules are usually "
            + "inverted. Re-run the steer step."), s.warning());

        Status agrees = status(true, AUTO, new Loaded(file("TALONFX", "TALONFX", allFour(true)), ""), "TALONFX");
        assertEquals("", agrees.warning());
    }

    @Test
    void driveDirectionsMustBeAllTheSameOrLeftAndRightOpposite() {
        Map<Corner, Boolean> same = Map.of(Corner.FRONT_LEFT, false, Corner.FRONT_RIGHT, false,
            Corner.BACK_LEFT, false, Corner.BACK_RIGHT, false);
        Map<Corner, Boolean> sides = Map.of(Corner.FRONT_LEFT, false, Corner.FRONT_RIGHT, true,
            Corner.BACK_LEFT, false, Corner.BACK_RIGHT, true);
        Map<Corner, Boolean> odd = Map.of(Corner.FRONT_LEFT, false, Corner.FRONT_RIGHT, false,
            Corner.BACK_LEFT, true, Corner.BACK_RIGHT, false);
        assertTrue(SwerveCalibration.crossCheck(Map.of(), same, "SDS_MK4I", Boolean.TRUE).isEmpty());
        assertTrue(SwerveCalibration.crossCheck(Map.of(), sides, "SDS_MK4I", Boolean.TRUE).isEmpty());
        List<String> w = SwerveCalibration.crossCheck(Map.of(), odd, "SDS_MK4I", Boolean.TRUE);
        assertEquals(1, w.size());
        assertTrue(w.get(0).contains("a wheel was probably pointed the wrong way"), w.get(0));
    }

    // ------------------------------------------------------------------
    // Only frc.robot.hardware reads the typed offsets and inversions
    // ------------------------------------------------------------------

    @Test
    void noCodeOutsideTheHardwarePackageReadsATypedOffsetOrInversion() throws Exception {
        Pattern reader = Pattern.compile("\\.(encoderOffsetRotations|driveInverted|turnInverted|motorFamily)\\(\\)");
        Path root = Path.of("src", "main", "java");
        Path hardware = root.resolve(Path.of("frc", "robot", "hardware"));
        List<String> problems = new ArrayList<>();
        try (Stream<Path> files = Files.walk(root)) {
            for (Path f : (Iterable<Path>) files::iterator) {
                if (!f.toString().endsWith(".java") || f.getParent().equals(hardware)) {
                    continue;
                }
                String[] lines = Files.readString(f).split("\n", -1);
                for (int i = 0; i < lines.length; i++) {
                    String code = lines[i].replaceAll("//.*$", "");
                    if (reader.matcher(code).find()) {
                        problems.add(root.relativize(f) + ":" + (i + 1) + ": " + lines[i].trim());
                    }
                }
            }
        }
        assertTrue(problems.isEmpty(), "Read SwerveCalibration (typed, then the file, then missing) instead; "
            + "an AUTO offset is NaN and an AUTO inversion is null:\n" + String.join("\n", problems));
    }
}
