package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;

import frc.robot.RobotHarness.Mode;
import frc.robot.Superstructure.SuperState;

/**
 * Pushing the stick away from you drives the robot away from you, whichever way
 * it faces and on both alliances. Field coordinates start at the blue wall, so
 * "away" is +X for blue and -X for red.
 */
class DrivingDirectionTest {

    private static final int LEFT_BUMPER = 5;

    private static RobotHarness h;

    @BeforeAll static void build() { h = new RobotHarness(); }
    @AfterAll static void close() { h.close(); }
    @BeforeEach void reset() { h.reset(RobotHarness.at(8, 4, 90)); } // facing sideways

    /** Where the robot went after 1 s with the left stick at (forward, left). */
    private static Pose2d drive(double forward, double left) {
        Pose2d from = h.pose();
        h.setMode(Mode.TELEOP);
        h.driver.setLeftY(-forward); // a gamepad reads -1 when pushed forward
        h.driver.setLeftX(-left);
        h.driver.notifyNewData();
        h.run(1.0);
        Pose2d to = h.pose();
        return new Pose2d(to.getX() - from.getX(), to.getY() - from.getY(), to.getRotation());
    }

    private static void assertWent(Pose2d moved, double directionX, double directionY) {
        double along = moved.getX() * directionX + moved.getY() * directionY;
        double across = moved.getX() * directionY - moved.getY() * directionX;
        assertTrue(along > 0.5, "went the right way: " + moved);
        assertEquals(0.0, across, 0.3, "and only that way: " + moved);
    }

    @Test
    void blueForwardIsAwayFromTheBlueWall() { assertWent(drive(1, 0), 1, 0); }

    @Test
    void blueLeftIsLeft() { assertWent(drive(0, 1), 0, 1); }

    @Test
    void redForwardIsAwayFromTheRedWall() {
        h.alliance(AllianceStationID.Red1);
        assertWent(drive(1, 0), -1, 0);
    }

    @Test
    void redLeftIsLeftForTheRedDriver() {
        h.alliance(AllianceStationID.Red1);
        assertWent(drive(0, 1), 0, -1);
    }

    @Test
    void theRightStickTurnsTheRobot() {
        h.setMode(Mode.TELEOP);
        h.driver.setRightX(-0.4); // to the left
        h.driver.notifyNewData();
        h.run(0.3);
        double degrees = h.pose().getRotation().getDegrees() - 90.0;
        assertTrue(degrees > 1.0 && degrees < 90.0, "counterclockwise: " + degrees);
    }

    /** LB while the robot faces away from the driver makes that direction "forward". */
    @Test
    void zeroHeadingMeansFacingAwayFromTheDriver() {
        for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
            h.reset(RobotHarness.at(8, 4, 33)); // a wrong heading
            h.alliance(station);
            h.setMode(Mode.TELEOP);
            h.run(0.1);
            h.driver.setRawButton(LEFT_BUMPER, true);
            h.driver.notifyNewData();
            h.run(0.1);
            double expected = station == AllianceStationID.Blue1 ? 0.0 : 180.0;
            assertEquals(expected, Math.abs(h.pose().getRotation().getDegrees()), 0.5, station.name());
            assertEquals(8.0, h.pose().getX(), 0.05, "the position stays");
        }
    }

    @Test
    void disablingSendsTheMechanismsHome() {
        h.setMode(Mode.TELEOP);
        h.run(0.1);
        h.operator.setRawButton(4, true); // Y: aim
        h.operator.notifyNewData();
        h.run(0.1);
        assertEquals(SuperState.AIM, h.robot.superstructureState());
        h.setMode(Mode.DISABLED);
        assertEquals(SuperState.START, h.robot.superstructureState());
    }
}
