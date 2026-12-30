package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.config.ModuleConfig;

import java.nio.file.Files;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;

import frc.robot.hardware.Resolved;
import frc.robot.subsystems.swerve.Swerve;

/** AutoAlign says why the robot stands still, and does not blame the field for a number in Constants. */
class AutoAlignMessageTest {

    @Test
    void aTopSpeedThatLeavesNoForceIsNamed() {
        ModuleConfig is = Swerve.pathPlannerConfig().moduleConfig;
        ModuleConfig slow = new ModuleConfig(is.wheelRadiusMeters, 0.1 * Resolved.Swerve.theoreticalMaxSpeedMps(),
            is.wheelCOF, is.driveMotor, is.driveCurrentLimit, 1);
        String why = AutoAlign.whyNoPath(new Pose2d(), slow);
        assertTrue(why.contains("MAX_LINEAR_SPEED_MPS"), why);
        assertFalse(why.contains("raise"), "a higher current limit does not repair this: " + why);
        why = AutoAlign.whyNoPath(new Pose2d(), is);
        assertTrue(why.contains("something blocks the way"), why);
        assertTrue(why.endsWith(".") && AutoAlign.whyNoPath(new Pose2d(), slow).endsWith("."), why);
    }

    /** This robot has a good speed, so a run of toPose cannot show which of the two it says. */
    @Test
    void toPoseSaysThat() throws Exception {
        String code = Files.readString(Path.of("src", "main", "java", "frc", "robot", "util", "AutoAlign.java"));
        assertTrue(code.replaceAll("\\s", "").contains("say(whyNoPath(target,Swerve.pathPlannerConfig().moduleConfig))"),
            "a robot that does not drive must say why, also when a number in Constants is the reason");
        assertFalse(code.contains("problem + \""), "each text ends with a period of its own");
    }
}
