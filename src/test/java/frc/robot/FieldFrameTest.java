package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * The robot tells Kinetic which field frame its poses are in. Kinetic stores
 * each file in its own frame, so a robot that stops naming its frame has every
 * pose drawn in the wrong place, with no error anywhere. The key and the value
 * are part of the template's contract with Kinetic, so both are spelled out here
 * rather than read back from the constants.
 */
class FieldFrameTest {

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void teardown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        HAL.shutdown();
    }

    @Test
    void robotPublishesItsFieldFrameForKinetic() {
        new RobotContainer(); // builds the Dashboard, which publishes the frame

        try (StringSubscriber frame = NetworkTableInstance.getDefault()
                .getStringTopic("/Kinetic/FieldFrame").subscribe("")) {
            assertEquals("wpilib-blue-corner", frame.get(),
                "the robot must publish /Kinetic/FieldFrame = wpilib-blue-corner, the frame"
                    + " VisionConstants.FIELD_LAYOUT is in");
        }
    }
}
