package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import java.util.Queue;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.DeviceIdentifier;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.InvertedValue;
import com.revrobotics.sim.SparkSimFaultManager;
import com.revrobotics.spark.SparkBase.Warnings;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.SwerveCalibration;
import frc.robot.hardware.SwerveCalibration.Corner;
import frc.robot.util.SparkUtil;

/** The small decisions the swerve makes about real devices. */
class SwerveDeviceTest {

    /** The calibration measures "not inverted" as counterclockwise. Swapped, every wheel runs backward. */
    @Test
    void invertedMeansClockwise() {
        assertEquals(InvertedValue.CounterClockwise_Positive, ModuleIOTalonFX.inverted(false));
        assertEquals(InvertedValue.Clockwise_Positive, ModuleIOTalonFX.inverted(true));
    }

    /**
     * A Pigeon 2 counts up counterclockwise, and the code must not flip that. The heading of
     * the whole swerve is checked, because that is what steers the robot.
     */
    @Test
    void turningCounterclockwiseRaisesTheHeading() throws InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        Swerve swerve = new Swerve(new GyroIOPigeon2(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
        var sim = new Pigeon2(SwerveConstants.PIGEON_ID, SwerveConstants.CAN_BUS_HANDLE).getSimState();
        double giveUp = Timer.getFPGATimestamp() + 5.0;
        do { // the simulated CAN bus runs in real time
            sim.setRawYaw(30.0);
            Thread.sleep(20);
            swerve.periodic();
        } while (Math.abs(swerve.getRotation().getDegrees()) < 1.0 && Timer.getFPGATimestamp() < giveUp);
        assertEquals(30.0, swerve.getRotation().getDegrees(), 1.0);
    }

    /**
     * The simulated devices take every setting, so the refusal is put in by hand. The module has
     * to pass it on, because Swerve refuses to drive only when it hears of it.
     */
    @Test
    void aRealModuleThatRefusedItsSettingsSaysSo() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        var config = new SwerveConstants.ModuleConfig(41, 42, 43);
        var measured = SwerveCalibration.boot().module(Corner.FRONT_LEFT);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true); // while disabled it would try again
        DriverStationSim.notifyNewData();
        for (ModuleIO module : new ModuleIO[] {
                new ModuleIOTalonFX(config, measured), new ModuleIONeo(config, measured)}) {
            ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
            var problem = module.getClass().getDeclaredField(module instanceof ModuleIONeo ? "settingsProblem" : "problem");
            problem.setAccessible(true);
            assertEquals("", problem.get(module), "the simulated devices took everything");
            problem.set(module, "drive motor 41 did not take its settings");
            module.updateInputs(in);
            assertEquals("drive motor 41 did not take its settings", in.problem, module.getClass().getSimpleName());
        }
    }

    private static Object part(Object owner, String name) throws ReflectiveOperationException {
        var field = owner.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return field.get(owner);
    }

    /** The steer motor reads the CANcoder from the bus itself. Without these signals it does not know its angle. */
    @Test
    void theCancoderKeepsSendingWhatTheSteerMotorReads() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        ModuleIOTalonFX module = new ModuleIOTalonFX(new SwerveConstants.ModuleConfig(51, 52, 53),
            SwerveCalibration.boot().module(Corner.FRONT_LEFT));
        CANcoder encoder = (CANcoder) part(module, "cancoder");
        double position = encoder.getPosition().getAppliedUpdateFrequency();
        double velocity = encoder.getVelocity().getAppliedUpdateFrequency();
        assertTrue(Math.min(position, velocity) >= 100.0, "position " + position + " Hz, velocity " + velocity + " Hz");
    }

    private static boolean reportsFast(SparkMax spark) {
        return spark.configAccessor.signals.getWarningsPeriodMs() == SparkUtil.RESTART_REPORT_MS;
    }

    /** With a wrong steering angle the wheel would push the robot sideways, so the module gets no power until it knows. */
    @Test
    void aNeoModuleThatRestartedGetsNoPowerUntilItKnowsItsAngle() throws ReflectiveOperationException, InterruptedException {
        assertTrue(HAL.initialize(500, 0));
        var config = new SwerveConstants.ModuleConfig(44, 45, 46);
        var measured = SwerveCalibration.boot().module(Corner.FRONT_LEFT);
        double raw = 0.25 - measured.deviceOffset(); // the wheel stands at 90 degrees
        var encoder = new CANcoder(46, SwerveConstants.CAN_BUS_HANDLE).getSimState();
        encoder.setSupplyVoltage(12.0);
        encoder.setRawPosition(raw);
        Thread.sleep(300);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        ModuleIONeo module = new ModuleIONeo(config, measured);
        SparkMax drive = (SparkMax) part(module, "driveMotor");
        SparkMax turn = (SparkMax) part(module, "turnMotor");
        ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
        // On a busy computer the simulated devices take their settings late. The module tries again while disabled.
        for (int i = 0; i < 250 && (i < 10 || !in.problem.isEmpty() || !reportsFast(drive) || !reportsFast(turn)); i++) {
            encoder.setRawPosition(raw);
            Thread.sleep(20);
            module.updateInputs(in);
        }
        assertEquals("", in.problem);
        assertTrue(reportsFast(drive), "drive motor");
        assertTrue(reportsFast(turn), "steer motor");
        assertEquals(90.0, in.turnPosition.getDegrees(), 1.0);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        // The wrong angle first, without a report. Then the report, with the angle still right.
        for (boolean reported : new boolean[] {false, true}) {
            String how = reported ? "reported" : "seen from the angle";
            var warnings = new SparkSimFaultManager(turn);
            if (reported) {
                warnings.setStickyWarnings(new Warnings(1 << 6));
            } else {
                turn.getEncoder().setPosition(0.0);
            }
            module.updateInputs(in);
            warnings.setStickyWarnings(new Warnings(0));
            assertTrue(in.steerLost, how);
            assertEquals(90.0, in.turnPosition.getDegrees(), 1.0, "the CANcoder still knows it, " + how);
            for (Runnable command : new Runnable[] {
                    () -> module.setDriveVelocity(20.0, 0.0), () -> module.setDriveOpenLoop(6.0)}) {
                command.run();
                assertEquals(0.0, drive.getClosedLoopController().getSetpoint(), 1e-6, how);
            }
            for (Runnable command : new Runnable[] {
                    () -> module.setTurnPosition(Rotation2d.fromDegrees(40.0)), () -> module.setTurnOpenLoop(6.0)}) {
                command.run();
                assertEquals(0.0, turn.getClosedLoopController().getSetpoint(), 1e-6, how);
            }
            module.updateInputs(in);
            assertFalse(in.steerLost, "it was told its angle, " + how);
            assertEquals(90.0, Math.toDegrees(turn.getEncoder().getPosition()), 1.0, how);
            module.setDriveVelocity(20.0, 0.0);
            assertEquals(20.0, drive.getClosedLoopController().getSetpoint(), 1e-6, "and it drives again, " + how);
        }

        var seeded = ModuleIONeo.class.getDeclaredField("seeded");
        seeded.setAccessible(true);
        seeded.setBoolean(module, false);
        module.updateInputs(in);
        assertTrue(in.problem.contains("steering angle is not known"), "never told its angle: Swerve must not drive");
    }

    /** Swerve takes the wrong step out of the pose only when it hears of the restart. */
    @Test
    void aNeoDriveMotorReportsARestart() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        ModuleIONeo module = new ModuleIONeo(new SwerveConstants.ModuleConfig(47, 48, 49),
            SwerveCalibration.boot().module(Corner.FRONT_LEFT));
        var warnings = new SparkSimFaultManager((SparkMax) part(module, "driveMotor"));
        ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
        module.updateInputs(in);
        assertFalse(in.driveRestarted);
        warnings.setStickyWarnings(new Warnings(1 << 6));
        module.updateInputs(in);
        assertTrue(in.driveRestarted);
        warnings.setStickyWarnings(new Warnings(0));
        module.updateInputs(in);
        assertFalse(in.driveRestarted, "one restart is one report");
    }

    /** With REV's own filter the speed is about 0.1 s old, and the speed loop swings. */
    @Test
    void theSpeedOfANeoDriveMotorIsFilteredLittle() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        ModuleIONeo module = new ModuleIONeo(new SwerveConstants.ModuleConfig(54, 55, 56),
            SwerveCalibration.boot().module(Corner.FRONT_LEFT));
        var encoder = ((SparkMax) part(module, "driveMotor")).configAccessor.encoder;
        assertEquals(10, encoder.getUvwMeasurementPeriod());
        assertEquals(2, encoder.getUvwAverageDepth());
    }

    /**
     * Typed numbers count before the file. So a run on a robot with typed ones changes nothing until the new
     * lines are pasted, and the robot has to say so.
     */
    @Test
    void aCalibrationThatTypedNumbersOverruleSaysSo() throws Exception {
        assertTrue(HAL.initialize(500, 0));
        Path file = SwerveCalibration.operatingFile();
        byte[] before = Files.exists(file) ? Files.readAllBytes(file) : null;
        SwerveConstants.ModuleConfig[] configs = SwerveConstants.MODULE_CONFIGS;
        SwerveConstants.ModuleConfig[] shipped = configs.clone();
        PrintStream console = System.out;
        var finish = Swerve.class.getDeclaredMethod("finishCalibration", SwerveCalibration.Routine.Result.class);
        finish.setAccessible(true);
        try {
            for (int i = 0; i < 4; i++) {
                configs[i] = new SwerveConstants.ModuleConfig(shipped[i].driveId(), shipped[i].turnId(), shipped[i].cancoderId());
            }
            var typed = new SwerveConstants.ModuleConfig(shipped[0].driveId(), shipped[0].turnId(), shipped[0].cancoderId(), 0.1234);
            var measured = Map.of(Corner.FRONT_LEFT, new SwerveCalibration.Measured(-0.3, false, true),
                Corner.BACK_LEFT, new SwerveCalibration.Measured(0.2, false, true));
            for (boolean pinned : new boolean[] {true, false}) {
                configs[0] = pinned ? typed
                    : new SwerveConstants.ModuleConfig(typed.driveId(), typed.turnId(), typed.cancoderId());
                Swerve swerve = new Swerve(new GyroIO() {}, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim());
                var printed = new ByteArrayOutputStream();
                System.setOut(new PrintStream(printed, true, StandardCharsets.UTF_8));
                finish.invoke(swerve, new SwerveCalibration.Routine.Result(measured, List.of("BACK_RIGHT was not measured.")));
                System.setOut(console);
                String text = printed.toString(StandardCharsets.UTF_8);
                String warning = swerve.getCalibrationWarning();
                assertEquals(pinned, warning.contains("NOT in use for FRONT_LEFT: the numbers typed"), warning);
                assertEquals(pinned, text.startsWith("[Swerve] The new swerve calibration is NOT in use"), text);
                assertTrue(text.contains("for the wheels that were not measured now are gone"), text);
            }
        } finally {
            System.setOut(console);
            System.arraycopy(shipped, 0, configs, 0, 4);
            if (before != null) {
                Files.write(file, before);
            } else {
                Files.deleteIfExists(file);
            }
        }
    }

    /** The samples of the drive motor must not end up as steering angles. */
    @Test
    void theOdometrySamplesAreNotMixedUp() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        ModuleIOTalonFX module = new ModuleIOTalonFX(new SwerveConstants.ModuleConfig(51, 52, 53),
            SwerveCalibration.boot().module(Corner.FRONT_LEFT));
        var thread = PhoenixOdometryThread.getInstance();
        var signals = (Object[]) part(thread, "signals");
        var queues = (List<?>) part(thread, "queues");
        for (String what : new String[] {"drivePosition", "turnPosition"}) {
            var sampled = (BaseStatusSignal) signals[queues.indexOf(part(module, what + "Queue"))];
            assertEquals("Position", sampled.getName(), what);
            var device = BaseStatusSignal.class.getDeclaredField("deviceIdentifier");
            device.setAccessible(true);
            assertEquals(what.equals("drivePosition") ? 51 : 52, ((DeviceIdentifier) device.get(sampled)).getDeviceID(), what);
            assertNotSame(part(module, what), sampled, "the main loop refreshes this one: " + what);
        }
        ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
        PhoenixOdometryThread.odometryLock.lock(); // the thread may run already, and adds its own samples
        try {
            for (Object[] sample : new Object[][] {
                    {"timestampQueue", 1.0}, {"drivePositionQueue", 0.5}, {"turnPositionQueue", 0.25}}) {
                queue(module, (String) sample[0]).clear();
                queue(module, (String) sample[0]).add((Double) sample[1]);
            }
            module.updateInputs(in);
        } finally {
            PhoenixOdometryThread.odometryLock.unlock();
        }
        assertEquals(Math.PI, in.odometryDrivePositionsRad[0], 1e-9);
        assertEquals(90.0, in.odometryTurnPositions[0].getDegrees(), 1e-9);
        assertEquals(1.0, in.odometryTimestamps[0], 1e-9);
    }

    @SuppressWarnings("unchecked")
    private static Queue<Double> queue(ModuleIOTalonFX module, String name) throws ReflectiveOperationException {
        return (Queue<Double>) part(module, name);
    }

    /** A SPARK forgets the steering angle when it loses power, so it must be told again. */
    @Test
    void aNeoModuleIsToldItsAngleAgain() {
        assertTrue(ModuleIONeo.needsSeed(false, 1.0, 1.0, 0.0), "never told");
        assertFalse(ModuleIONeo.needsSeed(true, 1.0, 1.02, 0.0), "agrees");
        assertFalse(ModuleIONeo.needsSeed(true, 1.0, 1.0 + 2 * Math.PI, 0.0), "a full turn is the same angle");
        assertTrue(ModuleIONeo.needsSeed(true, 1.0, 0.0, 0.0), "restarted at 0");
        assertFalse(ModuleIONeo.needsSeed(true, 1.0, 0.0, 3.0), "wait until it stands still");
    }
}
