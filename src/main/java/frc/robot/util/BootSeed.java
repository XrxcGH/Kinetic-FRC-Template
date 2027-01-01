package frc.robot.util;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.StatusSignal;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;

/**
 * Decides, each time the robot code starts, whether a mechanism's zero can be trusted.
 *
 * <p>A motor controller counts from (nearly) 0 when it gets power, and it keeps its count
 * when only the robot code starts again. So the start position may be written over the
 * count after a power-up, and never after a deploy: the arm would call wherever it is
 * parked START_ANGLE, and the next move would drive it through its hard stop.
 *
 * <p>The count alone does not tell the two apart. So the running code keeps a note about
 * each mechanism in /tmp, which is RAM on a roboRIO: a new start of the code finds it, a
 * new start of the roboRIO does not. <b>These are all the rules. When in doubt the
 * mechanism stays off, and the console says why.</b> "Reads 0" means: within the range that
 * the controller can count from after a power-up ({@link Zero#powerUpRange}).
 *
 * <table>
 * <caption>What happens at the start of the code, the first row that fits</caption>
 * <tr><th>What the code finds</th><th>What can have happened</th><th>What it does</th></tr>
 * <tr><td>1. The controller sends no position</td><td>no power, a loose wire</td><td>stays off</td></tr>
 * <tr><td>2. The note cannot be read</td><td>damaged, or from another version of this class</td>
 *     <td>stays off</td></tr>
 * <tr><td>3. No note, but other notes since the roboRIO started</td><td>a new or renamed mechanism, a deleted
 *     note</td><td>stays off</td></tr>
 * <tr><td>4a. No note at all, reads 0</td><td>the robot was turned on</td><td><b>sets the start position</b></td></tr>
 * <tr><td>4b. The same, but a SPARK does not report that it was just turned on</td><td>only the roboRIO restarted, or
 *     the report did not arrive, or the IO class did not ask for it</td><td>stays off</td></tr>
 * <tr><td>5a. No note at all, reads its start position, and that is not 0</td><td>only the roboRIO restarted, and
 *     the mechanism rests where it was turned on</td><td><b>keeps the count</b></td></tr>
 * <tr><td>5b. No note at all, reads something else</td><td>only the roboRIO restarted, or it was moved before the code
 *     ran</td><td>stays off</td></tr>
 * <tr><td>6. The note says that the zero was lost</td><td>a deploy does not find it again</td><td>stays off</td></tr>
 * <tr><td>7. The note is about other constants</td><td>START_ANGLE, the ratio, the direction, the CAN ID, or the motor
 *     maker was changed, and the count still means the old ones</td><td>stays off</td></tr>
 * <tr><td>8. Reads 0, and the note says that it stood elsewhere</td><td>the controller lost power while no code ran, or
 *     it moved there</td><td>stays off</td></tr>
 * <tr><td>9. Reads 0, and it stood there</td><td>a deploy</td><td><b>keeps the count</b></td></tr>
 * <tr><td>10. Reads something else</td><td>a deploy; it may have been moved meanwhile, and the controller has counted
 *     that</td><td><b>keeps the count</b></td></tr>
 * </table>
 *
 * <p>While the code runs, {@link ZeroWatch} finds a controller that loses power, and row 6
 * remembers it. Two things end "stays off": turning the whole robot off and on with the
 * mechanism in its start position, or code that knows the position from a sensor and calls
 * {@code resetEncoder()}, or {@link #positionIsKnown} in the constructor of the IO class.
 *
 * <p>What the code cannot see, so turn the whole robot off, and not only a part of it:
 * <ul>
 * <li>Only the roboRIO restarts (its reset button), and a mechanism with a TalonFX reads 0 without being
 *     at its start position. That looks like row 4a, also when its zero was lost before.
 * <li>The code before this one wrote no notes (an older version of this template). That
 *     looks like row 4a, 5a, or 5b.
 * <li>A controller has no power for less than about a second while the code runs, and the mechanism
 *     stood near 0 and is moved meanwhile. {@link ZeroWatch} takes that for a dip of the battery.
 * <li>A controller loses power while no code runs, and the mechanism stood near 0, or is
 *     moved out of the range of row 8 afterward. That looks like row 9 or 10.
 * <li>The robot is turned on while a mechanism is away from its start position. That looks
 *     like row 4a. When only the roboRIO restarts after that, it looks like row 5a.
 * <li>The notes cannot be written. The console says so. A deploy near 0 looks like row 4a then.
 * </ul>
 *
 * <p>Two motors with one mechanism name are a mistake in the code, and no question for this
 * table: both stay off until one of them gets another name.
 */
public final class BootSeed {
    private BootSeed() {}

    /**
     * What the count of a motor controller means. When one of these changes, an old count
     * means something else.
     *
     * @param mechanism     its name, the same as in its {@link ZeroWatch}: the NAME in its IO interface
     * @param controller    "TalonFX" or "SPARK"
     * @param canId         of the motor that counts
     * @param inverted      its direction
     * @param start         the position at power-up, in the mechanism's own units
     * @param perMotorTurn  how far one turn of the motor moves it, in those units
     * @param tolerance     how far it may sink or be pushed without having "moved", in those units
     * @param powerUpRange  how far from 0 the controller can start to count after a power-up
     * @param units         for the console, e.g. "deg"
     */
    public record Zero(String mechanism, String controller, int canId, boolean inverted, double start,
            double perMotorTurn, double tolerance, double powerUpRange, String units) {

        /** Everything that gives the count its meaning, as one word. */
        String meaning() {
            return controller + "/" + canId + "/" + inverted + "/" + start + "/" + perMotorTurn;
        }
    }

    /** A TalonFX starts to count at the angle of its rotor, so anywhere within one turn of the motor. */
    public static Zero talonFX(String mechanism, int canId, boolean inverted, double start, double perMotorTurn,
            double tolerance, String units) {
        return new Zero(mechanism, "TalonFX", canId, inverted, start, perMotorTurn, tolerance,
            tolerance + Math.abs(perMotorTurn), units);
    }

    /** A SPARK MAX with a NEO starts to count at 0. */
    public static Zero spark(String mechanism, int canId, boolean inverted, double start, double perMotorTurn,
            double tolerance, String units) {
        return new Zero(mechanism, "SPARK", canId, inverted, start, perMotorTurn, tolerance, tolerance, units);
    }

    // What this run of the code knows.
    private static final Map<String, String> STAY_OFF = new HashMap<>(); // and why
    private static final Map<String, Zero> ZEROS = new HashMap<>();
    private static final Map<String, String> WRITTEN = new HashMap<>();
    private static final Map<String, Note> FOUND = new HashMap<>(); // the notes from before this run
    private static final Set<String> USED_TWICE = new HashSet<>(); // names that two mechanisms have
    private static final Set<String> WATCHED = new HashSet<>(); // names that a ZeroWatch has
    private static final Set<String> TURNED_ON = new HashSet<>(); // their SPARK said that it was just turned on
    private static Boolean otherNotes; // were there any when this run of the code started?
    private static boolean warnedAboutWriting;

    // Tests put their own ones here.
    static boolean realRobot = RobotBase.isReal();
    static Path folder = folderFor(realRobot);
    static Supplier<String> bootId = BootSeed::readBootId;
    static Consumer<String> console = text -> DriverStation.reportError(text, false);

    /** /tmp is RAM on a roboRIO. A simulation keeps nothing: its motors start new each time, too. */
    static Path folderFor(boolean realRobot) { return realRobot ? Path.of("/tmp") : null; }

    /** Linux makes a new one each time it starts. */
    private static String readBootId() {
        try {
            return Files.readString(Path.of("/proc/sys/kernel/random/boot_id")).trim();
        } catch (IOException ex) {
            return "";
        }
    }

    /** For tests: as if the code had just started. */
    static void startOver() {
        STAY_OFF.clear();
        ZEROS.clear();
        WRITTEN.clear();
        FOUND.clear();
        USED_TWICE.clear();
        WATCHED.clear();
        TURNED_ON.clear();
        otherNotes = null;
        warnedAboutWriting = false;
    }
    private static final double FIRST_FRAME_TIMEOUT_SEC = 0.5;

    /** A TalonFX position that really came from the device (in the signal's rotations), or NaN. */
    public static double firstReading(StatusSignal<Angle> position) {
        position.waitForUpdate(FIRST_FRAME_TIMEOUT_SEC);
        return position.getStatus().isOK() ? position.getValueAsDouble() : Double.NaN;
    }

    /** A SPARK position that really came from the device (in the encoder's units), or NaN. */
    public static double firstReading(SparkBase motor, RelativeEncoder encoder) {
        if (RobotBase.isSimulation()) {
            return encoder.getPosition();
        }
        // REVLib has no "wait for a frame", but a SPARK that has sent nothing
        // reads a battery voltage of 0.
        if (!within(FIRST_FRAME_TIMEOUT_SEC, () -> motor.getBusVoltage() >= 4.0)) {
            return Double.NaN;
        }
        return firstPosition(FIRST_FRAME_TIMEOUT_SEC, encoder::getPosition, () -> motor.getLastError() == REVLibError.kOk);
    }

    /**
     * The voltage and the position come in different messages, and REVLib says 0 until the first position is
     * there. So a 0 counts only when nothing else came in all that time, and REVLib reports no error.
     */
    static double firstPosition(double seconds, DoubleSupplier position, BooleanSupplier noError) {
        double[] last = {Double.NaN};
        within(seconds, () -> {
            double now = position.getAsDouble(); // first the position: the error is about the last call
            last[0] = noError.getAsBoolean() ? now : Double.NaN;
            return Math.abs(last[0]) > 0; // false for NaN too
        });
        return last[0];
    }

    /**
     * Asks a SPARK whether it was just turned on (rows 4a and 4b). Call it before the SPARK is configured, and before
     * {@link SparkUtil#restarted}, which clears that report. So after only the roboRIO restarted, the report is gone.
     */
    public static void askIfTurnedOn(String mechanism, SparkBase motor) {
        // A simulated SPARK always starts new, and never reports it.
        askIfTurnedOn(mechanism, FIRST_FRAME_TIMEOUT_SEC,
            () -> RobotBase.isSimulation() || motor.getStickyWarnings().hasReset);
    }

    static void askIfTurnedOn(String mechanism, double seconds, BooleanSupplier hasReset) {
        // With notes this is a deploy, so the answer does not matter, and nobody has to wait for it.
        if (!otherNotes() && within(seconds, hasReset)) {
            TURNED_ON.add(key(mechanism));
        }
    }

    /**
     * Waits until this is true. False when that did not happen in time.
     *
     * <p>This needs getFPGATimestamp. AdvantageKit stops the clock of
     * {@code Timer.getTimestamp()} while the robot is being built, so a wait that looks
     * at that one never ends, and the robot code never starts.
     */
    static boolean within(double seconds, BooleanSupplier happened) {
        double giveUp = Timer.getFPGATimestamp() + seconds;
        while (!happened.getAsBoolean()) {
            if (Timer.getFPGATimestamp() > giveUp) {
                return false;
            }
            Timer.delay(0.01);
        }
        return true;
    }

    /** True when nobody knows where this mechanism is, so it must not move. The console said why. */
    public static boolean gaveNoPosition(String mechanism) { return STAY_OFF.containsKey(key(mechanism)); }

    /**
     * An absolute encoder has just said where the mechanism is, and its motor controller took that position
     * (Sensors.java, entry 6). So it may move, whatever {@link #isFreshPowerCycle} decided before. Call it in
     * the constructor of the IO class. Once the robot runs it is too late: {@code resetEncoder()} works then.
     */
    public static void positionIsKnown(String mechanism) {
        if (!isUsedTwice(mechanism)) {
            STAY_OFF.remove(key(mechanism));
        }
    }

    /** For tests: the reason, or null. */
    static String whyOff(String mechanism) { return STAY_OFF.get(key(mechanism)); }

    /**
     * Follows the table above. True when the robot was just turned on, so the caller has to
     * write the start position into the motor controller. False when its count stays as it is.
     * Then {@link #gaveNoPosition} says whether the mechanism has to stay off.
     *
     * @param reading a {@code firstReading(...)}: read too early, a position is 0 before the
     *                device has sent anything, which looks like a power-up
     */
    public static boolean isFreshPowerCycle(Zero zero, double reading) {
        String name = zero.mechanism();
        otherNotes(); // before this start writes its own ones
        Zero other = ZEROS.get(key(name));
        if (other != null && other.canId() != zero.canId()) {
            stopBoth(other, zero, reading);
            return false;
        }
        ZEROS.put(key(name), zero);

        boolean readsZero = Math.abs(reading) <= zero.powerUpRange();
        Note note = readNote(name);
        FOUND.put(key(name), note);
        String doubt = doubt(zero, note, reading, readsZero);
        if (doubt != null) {
            STAY_OFF.put(key(name), doubt);
            console.accept("[" + name + "] Boot: " + doubt + ". So nobody knows where it is, and it stays "
                + "switched off. Put it in its start position, and turn the whole robot off and on.");
            remember(name, Double.NaN, true);
            return false;
        }
        boolean turnedOn = note == null && readsZero;
        remember(name, turnedOn ? zero.start() : reading, false);
        if (!turnedOn) {
            System.out.println("[" + name + "] Boot: encoder already reads " + String.format("%.2f", reading) + " "
                + zero.units() + " - keeping it. The motor controller kept its power, so the"
                + " existing position is the better information.");
        }
        return turnedOn;
    }

    /**
     * Writes the start position after {@link #isFreshPowerCycle} said so. A controller can miss a message.
     * One that never takes it goes on counting from another place, so its mechanism stays off.
     *
     * @param write sets the position, and says whether the controller took it
     * @return false when it stays off
     */
    public static boolean writeStart(String mechanism, BooleanSupplier write) {
        for (int i = 0; i < 5; i++) {
            if (write.getAsBoolean()) {
                return true;
            }
        }
        String why = "the motor controller did not take its start position. Check its CAN wiring";
        STAY_OFF.put(key(mechanism), why);
        console.accept("[" + mechanism + "] Boot: " + why + ". It stays switched off. Put it in its start position, "
            + "and turn the whole robot off and on.");
        remember(mechanism, Double.NaN, true);
        return false;
    }

    /** Two motors use one name. The note stays with the one that it was about, so that one works when the names are right. */
    private static void stopBoth(Zero first, Zero second, double reading) {
        String name = second.mechanism();
        Note found = FOUND.get(key(name));
        if (found != null && found.meaning().equals(second.meaning())) {
            ZEROS.put(key(name), second);
            WRITTEN.remove(key(name));
            remember(name, reading, doubt(second, found, reading, Math.abs(reading) <= second.powerUpRange()) != null);
        }
        USED_TWICE.add(key(name));
        String why = "two mechanisms use the name " + name + ", with the CAN IDs " + first.canId() + " and " + second.canId();
        STAY_OFF.put(key(name), why);
        console.accept("[" + name + "] Boot: " + why + ". This is a mistake in the code, and both stay "
            + "switched off. Give the copy a name of its own: see \"Adding or removing a mechanism\" in the README.");
    }

    /** True when two mechanisms have this name, so nothing that is known under it can be trusted. */
    static boolean isUsedTwice(String mechanism) { return USED_TWICE.contains(key(mechanism)); }

    /** A {@link ZeroWatch} starts. Two with one name would write down the lost zero of one motor for the other. */
    static void watch(String mechanism) {
        if (folder != null && !WATCHED.add(key(mechanism))) {
            USED_TWICE.add(key(mechanism));
        }
    }

    /** True when no motor has this name, so a zero that is lost now would be forgotten at the next deploy. */
    static boolean isUnknown(String mechanism) { return folder != null && !ZEROS.containsKey(key(mechanism)); }

    /** For tests: what the IO class said about its motor. */
    public static Zero zero(String mechanism) { return ZEROS.get(key(mechanism)); }

    /** Why the mechanism has to stay off, or null. */
    private static String doubt(Zero zero, Note note, double reading, boolean readsZero) {
        if (Double.isNaN(reading)) {
            return "the motor controller sent no position. Check its power and CAN wiring";
        }
        if (folder == null) {
            return realRobot ? "this robot keeps no notes about its mechanisms. BootSeed.folder is not set" : null;
        }
        if (note == null) {
            boolean readsStart = Math.abs(reading - zero.start()) <= zero.tolerance();
            return otherNotes() ? "the code has run since the robot was turned on, but it knew nothing about this mechanism"
                : readsZero && zero.controller().equals("SPARK") && !TURNED_ON.contains(key(zero.mechanism()))
                    ? "it reads about 0, but its SPARK does not report that it was just turned on. Only the roboRIO restarted, "
                        + "the report did not arrive, or its IO class does not call BootSeed.askIfTurnedOn before configure"
                : readsZero || readsStart ? null
                : String.format(Locale.ROOT, "it reads %.1f %s, and nothing says that this is right. Only the roboRIO "
                    + "restarted, or the mechanism was moved before the code ran", reading, zero.units());
        }
        if (note.damaged()) {
            return "the note about it in " + folder + " cannot be read";
        }
        if (note.lost()) {
            return "its zero was lost, or its motor controller did not answer, before the code started again";
        }
        if (!note.meaning().equals(zero.meaning())) {
            return "its start position, gear ratio, direction, CAN ID, or motor in Constants was changed while its motor "
                + "controller had power";
        }
        // "Away" has no number, and a comparison with NaN is false.
        boolean stoodThere = Math.abs(reading - note.position()) <= 2.0 * zero.tolerance();
        if (readsZero && !stoodThere) {
            return "it did not stand here before the code started again. Its motor controller lost power meanwhile, or "
                + "it moved";
        }
        return null;
    }

    /** What the code before this one wrote down. The position is NaN when it was far from 0. */
    private record Note(boolean damaged, boolean lost, double position, String meaning) {}

    /** The note about this mechanism since the roboRIO started, or null. */
    private static Note readNote(String mechanism) {
        if (folder == null || !Files.exists(folder.resolve(file(mechanism)))) {
            return null;
        }
        Note damaged = new Note(true, false, Double.NaN, "");
        try {
            String[] parts = Files.readString(folder.resolve(file(mechanism))).trim().split(" ");
            if (parts.length != 4 || !parts[0].equals(VERSION)) {
                return damaged;
            }
            if (!parts[1].equals(bootId.get())) {
                return null; // from before the roboRIO restarted
            }
            boolean number = !parts[2].equals(LOST) && !parts[2].equals(AWAY);
            return new Note(false, parts[2].equals(LOST), number ? Double.parseDouble(parts[2]) : Double.NaN, parts[3]);
        } catch (IOException | RuntimeException ex) {
            return damaged;
        }
    }

    private static final String VERSION = "v2";
    private static final String LOST = "LOST";
    private static final String AWAY = "AWAY";

    /** Whether code before this one has written any note since the roboRIO started. */
    private static boolean otherNotes() {
        if (otherNotes == null) {
            otherNotes = anyNotes();
        }
        return otherNotes;
    }

    private static boolean anyNotes() {
        if (folder == null) {
            return false;
        }
        try (var files = Files.list(folder)) {
            List<Path> notes = files.filter(f -> f.getFileName().toString().startsWith(PREFIX)).toList();
            for (Path note : notes) {
                if (readNote(note.getFileName().toString().substring(PREFIX.length())) != null) {
                    return true;
                }
            }
            return false;
        } catch (IOException ex) {
            return false;
        }
    }

    /**
     * Writes down what the next start of the code has to know. {@link ZeroWatch} calls this in
     * every loop. Far from 0 the place does not matter, so the file is written only near 0,
     * when the mechanism has moved, and when its zero is lost or set again.
     */
    static void remember(String mechanism, double position, boolean lost) {
        Zero zero = ZEROS.get(key(mechanism));
        if (folder == null || zero == null || isUsedTwice(mechanism) || !lost && Double.isNaN(position)) {
            return;
        }
        String before = WRITTEN.get(key(mechanism));
        String now = lost ? LOST
            : Math.abs(position) > zero.powerUpRange() + 2.0 * zero.tolerance() ? AWAY
            : Double.toString(position);
        boolean bothNumbers = before != null && !before.equals(LOST) && !before.equals(AWAY)
            && !now.equals(LOST) && !now.equals(AWAY);
        if (now.equals(before)
                || bothNumbers && Math.abs(position - Double.parseDouble(before)) <= zero.tolerance()) {
            return;
        }
        WRITTEN.put(key(mechanism), now);
        Path file = folder.resolve(file(mechanism));
        try {
            String boot = bootId.get();
            if (boot.isEmpty()) {
                throw new IOException("this computer has no boot ID");
            }
            Path unfinished = folder.resolve("new-" + file(mechanism));
            Files.writeString(unfinished, String.join(" ", VERSION, boot, now, zero.meaning()));
            Files.move(unfinished, file, StandardCopyOption.REPLACE_EXISTING);
        } catch (IOException | RuntimeException ex) {
            cannotWrite(file, ex);
        }
    }

    /** An old note would be worse than none. */
    private static void cannotWrite(Path file, Exception why) {
        try {
            Files.deleteIfExists(file);
        } catch (IOException | RuntimeException ex) {
            why.addSuppressed(ex);
        }
        if (!warnedAboutWriting) {
            warnedAboutWriting = true;
            console.accept("[BootSeed] Could not write to " + folder + " (" + why.getMessage()
                + "). After each deploy, put every mechanism in its start position, and turn the robot off and on.");
        }
    }

    private static final String PREFIX = "frc-zero-";

    private static String key(String mechanism) { return mechanism.toLowerCase(Locale.ROOT); }
    private static String file(String mechanism) { return PREFIX + key(mechanism); }
}