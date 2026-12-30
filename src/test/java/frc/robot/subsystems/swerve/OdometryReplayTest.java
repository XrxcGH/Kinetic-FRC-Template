package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

class OdometryReplayTest {

    /** Several samples of one gap can be in doubt. The camera frames after the first one already saw a wrong pose. */
    @Test
    void aFrameIsOldOnlyWhenItIsFromBeforeTheFirstStep() {
        OdometryReplay replay = new OdometryReplay(new SwerveDriveKinematics(
            new Translation2d(1, 1), new Translation2d(1, -1), new Translation2d(-1, 1), new Translation2d(-1, -1)), 10);
        OdometryReplay.State before = new OdometryReplay.State(Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero,
            List.of(), Pose2d.kZero, Pose2d.kZero, Rotation2d.kZero);
        assertFalse(replay.isOlderThanTheStep(0.5), "nothing is in doubt");
        replay.nextLoop();
        replay.doubt(before, 1.0);
        replay.doubt(before, 2.0);
        assertTrue(replay.isOlderThanTheStep(0.5));
        assertFalse(replay.isOlderThanTheStep(1.5));
        replay.forget();
        assertFalse(replay.isOlderThanTheStep(0.5));
    }
}
