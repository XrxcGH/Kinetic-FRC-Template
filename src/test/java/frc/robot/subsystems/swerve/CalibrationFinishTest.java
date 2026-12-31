package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.SwerveCalibration;
import frc.robot.hardware.SwerveCalibration.Corner;

/** What the robot says after a calibration. It has its own class because the odometry thread of real devices starts only once. */
class CalibrationFinishTest {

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
}
