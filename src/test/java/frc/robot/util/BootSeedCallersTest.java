package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.DoublePredicate;
import java.util.function.Function;
import java.util.function.Supplier;
import java.util.function.ToDoubleFunction;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.subsystems.Mechanism;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIONeo;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.climber.ClimberIONeo;
import frc.robot.subsystems.climber.ClimberIOTalonFX;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIONeo;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIONeo;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.subsystems.wrist.WristIOTalonFX;

/**
 * Every mechanism, with either motor maker, asks {@link BootSeed} about the right numbers,
 * listens to the answer, and keeps the note up to date while it runs.
 */
class BootSeedCallersTest {
    @TempDir Path folder;

    @BeforeAll
    static void build() {
        assertTrue(HAL.initialize(500, 0));
        assertNull(BootSeed.folder, "a simulation keeps no notes");
    }

    @AfterEach
    void likeASimulation() {
        BootSeed.folder = null;
        BootSeed.startOver();
    }

    private String note(String name) throws Exception { return Files.readString(folder.resolve("frc-zero-" + name)); }

    /** Builds the motor side as on a robot that was just turned on, and then the mechanism on top. */
    private <T> void check(String name, String controller, int canId, boolean inverted, double start,
            double perMotorTurn, double tolerance, String units, Supplier<T> motorSide, Function<T, Mechanism> whole,
            ToDoubleFunction<T> read) throws Exception {
        String what = name + " with a " + controller;
        boolean kraken = controller.equals("TalonFX");
        TalonFX motor = kraken ? new TalonFX(canId, SwerveConstants.CAN_BUS_HANDLE) : null; // closing it resets the simulation
        if (kraken) {
            startsAwayFromZero(name, motor, start, perMotorTurn, tolerance, motorSide);
            turnTo(motor, 0.4, name); // a TalonFX does not always start to count at 0
        }
        BootSeed.folder = folder;
        BootSeed.bootId = () -> "boot-" + controller;
        T io = null;
        for (int tries = 0; tries < 5 && (io == null || BootSeed.gaveNoPosition(name)); tries++) {
            BootSeed.startOver(); // again, because a busy computer can answer too late, and then it must stay off
            Files.deleteIfExists(folder.resolve("frc-zero-" + name));
            io = motorSide.get();
        }
        assertNull(BootSeed.whyOff(name), what);
        double counted = kraken ? 0.4 * perMotorTurn : 0.0; // before the start position was written over it
        if (kraken) {
            double said = positionWhen(motor, at -> Math.abs(at * perRotation(units) - start) < 0.1 * perMotorTurn) * perRotation(units);
            assertEquals(start, said, 0.1 * perMotorTurn, what + ": the start position must be written into it");
        }
        String[] parts = note(name).split(" ");
        String[] meaning = parts[3].split("/");
        assertEquals(controller, meaning[0], what);
        assertEquals(canId, Integer.parseInt(meaning[1]), what);
        assertEquals(inverted, Boolean.parseBoolean(meaning[2]), what);
        assertEquals(start, Double.parseDouble(meaning[3]), 1e-9, what);
        assertEquals(perMotorTurn, Double.parseDouble(meaning[4]), 1e-9, what);
        assertEquals(tolerance, BootSeed.zero(name).tolerance(), 1e-9, what);
        assertEquals(tolerance + (controller.equals("TalonFX") ? perMotorTurn : 0.0),
            BootSeed.zero(name).powerUpRange(), 1e-9, what);
        assertEquals(units, BootSeed.zero(name).units(), what);
        assertFalse(BootSeed.gaveNoPosition(name), what);
        for (int i = 0; i < 25; i++) {
            read.applyAsDouble(io);
            Thread.sleep(20); // the simulated controllers answer in real time
        }
        // The simulation then turns the rotor back to 0, to one side or the other. The simulated elevator rests on its lower limit.
        double rest = kraken && name.equals("elevator") ? Math.abs(ElevatorConstants.MIN_POSITION) : 0.0;
        double resolution = kraken ? perRotation(units) / 2048.0 : 0.0; // two readings, each in steps of 1/4096 of a rotation
        assertEquals(counted, Math.abs(Math.abs(read.applyAsDouble(io) - start) - rest),
            Math.max(0.02, Math.abs(start) / 50.0) + counted / 20.0 + resolution, what);

        Mechanism mechanism = whole.apply(io);
        mechanism.periodic();
        assertFalse(mechanism.isZeroLost(), what);
        // While it runs, the note follows it.
        BootSeed.remember(name, Double.NaN, true);
        assertTrue(note(name).contains(" LOST "), what);
        for (int i = 0; i < 100 && note(name).contains(" LOST "); i++) { // it writes only what the motor has just said
            Thread.sleep(20);
            mechanism.periodic();
        }
        assertFalse(note(name).contains(" LOST "), what);

        // The code starts again and cannot trust the position.
        BootSeed.startOver();
        BootSeed.isFreshPowerCycle(BootSeed.spark(name, 0, false, 0.0, 1.0, 1.0, ""), Double.NaN);
        mechanism.periodic();
        assertTrue(mechanism.isZeroLost(), what);
        assertTrue(note(name).contains(" LOST "), what);
    }

    private static double perRotation(String units) {
        return units.equals("deg") ? 360.0 : units.equals("in") ? ElevatorConstants.INCHES_PER_DRUM_ROTATION : 1.0;
    }

    /** The first position of this TalonFX that fits, or the last one after 5 s. The simulated controllers answer in real time. */
    private static double positionWhen(TalonFX motor, DoublePredicate fits) {
        var position = motor.getPosition();
        for (int i = 0; i < 100; i++) {
            if (position.waitForUpdate(0.05).getStatus().isOK() && fits.test(position.getValueAsDouble())) {
                break;
            }
        }
        return position.getValueAsDouble();
    }

    /** Turns the rotor, and waits until the motor says so. In which unit it says so does not matter here. */
    private static void turnTo(TalonFX motor, double turns, String name) {
        // It still has the settings of the last simulated run, from the folder ctre_sim.
        for (int i = 0; i < 5 && !motor.getConfigurator().apply(new TalonFXConfiguration(), 1.0).isOK(); i++) { }
        double before = positionWhen(motor, at -> true);
        motor.getSimState().setRawRotorPosition(turns);
        assertTrue(positionWhen(motor, at -> Math.abs(at - before) > 1e-6) != before, name
            + ": the simulated motor did not turn. Run the test again. If that does not help, delete the folder ctre_sim");
    }

    /**
     * The motor has turned before the code starts, and there is no note. The reason names the reading, so
     * this also finds a reading in rotations where degrees or inches are meant. (A SPARK converts by itself,
     * and a simulated one always starts at 0.)
     */
    private void startsAwayFromZero(String name, TalonFX motor, double start, double perMotorTurn, double tolerance,
            Supplier<?> motorSide) throws Exception {
        // Away from 0 and from the start position, with every gear ratio and start angle.
        double away = Math.abs(start) + 10.0 * tolerance + 2.0 * perMotorTurn;
        turnTo(motor, away / perMotorTurn, name);
        BootSeed.folder = Files.createDirectories(folder.resolve("away"));
        BootSeed.bootId = () -> "boot-away";
        String why = "";
        double read = Double.NaN;
        for (int tries = 0; tries < 5 && !(Math.abs(read - away) <= 0.06 + away / 100.0); tries++) {
            BootSeed.startOver(); // again, because a busy computer can answer too late or with an old position
            Files.deleteIfExists(BootSeed.folder.resolve("frc-zero-" + name));
            motorSide.get();
            why = String.valueOf(BootSeed.whyOff(name));
            read = why.startsWith("it reads ") ? Math.abs(Double.parseDouble(why.split(" ")[2])) : Double.NaN;
        }
        assertEquals(away, read, 0.06 + away / 100.0, name + " stands there, and BootSeed must refuse that. It says: " + why);
    }

    /**
     * A simulated controller always takes its position, so this reads the code. Only the motor that counts decides
     * whether the mechanism stays off: the follower of the elevator copies the leader, wherever it counts from.
     * The names of the variables and of the mechanism are free, and so are comments and line breaks.
     */
    @Test
    void theAnswerOfTheMotorThatCountsDecides() throws Exception {
        String ok = "(REVLibError\\.)?kOk";
        // The motor or encoder that BootSeed reads. The same one must take the start position.
        Pattern counts = Pattern.compile("BootSeed\\.firstReading\\((?:(\\w+)\\.getPosition\\(\\)|\\w+,(\\w+))\\)");
        // A simulated SPARK always starts at 0, so no other test sees this one.
        Pattern sparkReads = Pattern.compile("BootSeed\\.isFreshPowerCycle\\(\\w+,BootSeed\\.firstReading\\(\\w+,\\w+\\)\\)");
        try (Stream<Path> files = Files.walk(Path.of("src", "main", "java", "frc", "robot", "subsystems"))) {
            for (Path file : files.filter(f -> f.toString().endsWith(".java")).toList()) {
                String code = Files.readString(file).replaceAll("(?s)(\"[^\"\\n]*\")|/\\*.*?\\*/|//[^\\n]*", "$1")
                    .replaceAll("\\s|\\bthis\\.", "");
                if (code.contains("BootSeed.isFreshPowerCycle(") && !code.contains("BootSeed.positionIsKnown(")) {
                    Matcher reads = counts.matcher(code);
                    assertTrue(reads.find(), file + ": BootSeed must get BootSeed.firstReading(...), written as in ArmIOTalonFX or ArmIONeo");
                    String write = (reads.group(1) != null ? reads.group(1) : reads.group(2)) + "\\.setPosition\\([^;&]+\\)";
                    assertTrue(Pattern.compile("BootSeed\\.writeStart\\((\\w+\\.)?NAME,\\(\\)->(\\{return)?(" + write + "(\\.isOK\\(\\)|=="
                        + ok + ")|" + ok + "==" + write + ")(;\\})?\\)").matcher(code).find(), file + ": it must stay off when its "
                        + "motor does not take the start position. Or it does, and is written in another way than in ArmIOTalonFX or "
                        + "ArmIONeo: then write it like there");
                    assertTrue(!code.matches("(?s).*(new(Strict)?Follower\\(|\\.follow\\().*") || followerReports(code,
                        reads.group(1) != null ? reads.group(1) : reads.group(2)), file + ": an alert must name a follower "
                            + "that does not take the start position, as in ElevatorIOTalonFX: "
                            + "tryUntilOk(5, \"<your mechanism> follower \" + follower.getDeviceID(), ...)");
                    if (code.contains("newSparkMax(")) {
                        assertTrue(sparkReads.matcher(code).find(), file + ": BootSeed must get "
                            + "the reading as it is. A SPARK already converts it to degrees or inches");
                        Matcher motor = Pattern.compile("BootSeed\\.firstReading\\((\\w+),").matcher(code);
                        assertTrue(motor.find(), file.toString());
                        Matcher asks = Pattern.compile("BootSeed\\.askIfTurnedOn\\((\\w+\\.)?NAME," + motor.group(1) + "\\);").matcher(code);
                        assertTrue(asks.find() && asks.start() < code.indexOf(motor.group(1) + ".configure("), file + ": call "
                            + "BootSeed.askIfTurnedOn(NAME, " + motor.group(1) + ") before " + motor.group(1) + ".configure(...), as in ArmIONeo");
                        // Read back from a simulated SPARK, this setting is always false.
                        assertTrue(code.contains(".primaryEncoderPositionAlwaysOn(true)"), file + ": the SPARK must send its position before "
                            + "anybody asks for it: primaryEncoderPositionAlwaysOn(true), as in ArmIONeo");
                    }
                }
            }
        }
    }

    /**
     * True when the motor that is told to follow is the one that gets the start position in a tryUntilOk that names it,
     * and BootSeed does not read that one.
     */
    private static boolean followerReports(String code, String counted) {
        Matcher follows = Pattern.compile("(\\w+)\\.setControl\\(new(Strict)?Follower\\(").matcher(code);
        String follower = null;
        if (follows.find()) {
            follower = follows.group(1);
        } else { // a SPARK follows through its config
            Matcher config = Pattern.compile("(\\w+)\\.follow\\(").matcher(code);
            if (config.find()) {
                Matcher motor = Pattern.compile("(\\w+)\\.configure\\(" + config.group(1) + ",").matcher(code);
                follower = motor.find() ? motor.group(1) : null;
            }
        }
        if (follower == null) {
            return false;
        }
        String written = follower; // or its encoder
        Matcher encoder = Pattern.compile("(\\w+)=" + follower + "\\.getEncoder\\(\\)").matcher(code);
        if (encoder.find()) {
            written = encoder.group(1);
        }
        return !follower.equals(counted) && !written.equals(counted)
            && Pattern.compile("tryUntilOk\\(\\d+,\"[^\"]+\"\\+" + follower + "\\.getDeviceI[dD]\\(\\),\\(\\)->(\\{return)?"
                + written + "\\.setPosition\\([^;&]+\\)(;\\})?\\)").matcher(code).find();
    }

    @Test
    void theArm() throws Exception {
        ArmIO.ArmIOInputs in = new ArmIO.ArmIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("arm", spark ? "SPARK" : "TalonFX", ArmConstants.MOTOR_ID, ArmConstants.INVERTED,
                ArmConstants.START_ANGLE, 360.0 / ArmConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg",
                () -> spark ? new ArmIONeo() : new ArmIOTalonFX(), Arm::new,
                io -> { io.updateInputs(in); return in.positionDeg; });
        }
    }

    @Test
    void theWrist() throws Exception {
        WristIO.WristIOInputs in = new WristIO.WristIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("wrist", spark ? "SPARK" : "TalonFX", WristConstants.MOTOR_ID, WristConstants.INVERTED,
                WristConstants.START_ANGLE, 360.0 / WristConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg",
                () -> spark ? new WristIONeo() : new WristIOTalonFX(), Wrist::new,
                io -> { io.updateInputs(in); return in.positionDeg; });
        }
    }

    @Test
    void theIntake() throws Exception {
        IntakeIO.IntakeIOInputs in = new IntakeIO.IntakeIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("intake", spark ? "SPARK" : "TalonFX", IntakeConstants.PIVOT_ID, IntakeConstants.PIVOT_INVERTED,
                IntakeConstants.PIVOT_START_ANGLE, 360.0 / IntakeConstants.PIVOT_GEAR_RATIO,
                Constants.REDEPLOY_DETECT_DEG, "deg",
                () -> spark ? new IntakeIONeo() : new IntakeIOTalonFX(), Intake::new,
                io -> { io.updateInputs(in); return in.pivotPositionDeg; });
        }
    }

    @Test
    void theTurret() throws Exception {
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("turret", spark ? "SPARK" : "TalonFX", TurretConstants.MOTOR_ID, TurretConstants.INVERTED,
                0.0, 360.0 / TurretConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_DEG, "deg",
                () -> spark ? new TurretIONeo() : new TurretIOTalonFX(), Turret::new,
                io -> { io.updateInputs(in); return in.positionDeg; });
        }
    }

    @Test
    void theClimber() throws Exception {
        ClimberIO.ClimberIOInputs in = new ClimberIO.ClimberIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("climber", spark ? "SPARK" : "TalonFX", ClimberConstants.MOTOR_ID, ClimberConstants.INVERTED,
                0.0, 1.0 / ClimberConstants.GEAR_RATIO, Constants.REDEPLOY_DETECT_ROTATIONS, "rot",
                () -> spark ? new ClimberIONeo() : new ClimberIOTalonFX(), Climber::new,
                io -> { io.updateInputs(in); return in.positionRotations; });
        }
    }

    @Test
    void theElevator() throws Exception {
        ElevatorIO.ElevatorIOInputs in = new ElevatorIO.ElevatorIOInputs();
        for (boolean spark : new boolean[] {false, true}) {
            check("elevator", spark ? "SPARK" : "TalonFX", ElevatorConstants.LEADER_ID, ElevatorConstants.LEADER_INVERTED,
                0.0, ElevatorConstants.INCHES_PER_DRUM_ROTATION / ElevatorConstants.GEAR_RATIO,
                Constants.REDEPLOY_DETECT_INCHES, "in",
                () -> spark ? new ElevatorIONeo() : new ElevatorIOTalonFX(), Elevator::new,
                io -> { io.updateInputs(in); return in.positionInches; });
        }
    }
}