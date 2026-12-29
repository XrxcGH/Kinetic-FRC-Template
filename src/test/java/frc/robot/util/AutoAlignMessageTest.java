package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.config.ModuleConfig;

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
        why = AutoAlign.whyNoPath(new Pose2d(), is);
        assertTrue(why.contains("something blocks the way"), why);
    }
}
