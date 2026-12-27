package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.jupiter.api.Test;

/**
 * A test cannot build {@link Robot} itself (it opens network ports), so {@link RobotHarness}
 * copies its mode methods. This checks that Robot.java really makes those calls.
 */
class RobotModeCallsTest {

    /** The code of one method of Robot.java, without its comments. */
    private static String body(String method) throws IOException {
        String source = Files.readString(Path.of("src/main/java/frc/robot/Robot.java"))
            .replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("//[^\\r\\n]*", "");
        Matcher m = Pattern.compile("(?s)(?:public|protected) void " + method + "\\(\\) \\{(.*?)\\R    \\}").matcher(source);
        assertEquals(true, m.find(), "Robot.java has no " + method);
        return m.group(1);
    }

    private static void calls(String method, String call) throws IOException {
        assertEquals(true, body(method).contains(call), "Robot." + method + " must call " + call);
    }

    @Test
    void oldButtonPressesAreForgottenAtEveryStart() throws IOException {
        calls("autonomousExit", "m_robotContainer.forgetButtonPresses()");
        calls("teleopInit", "m_robotContainer.forgetButtonPresses()");
        calls("testInit", "m_robotContainer.forgetButtonPresses()");
    }

    /** The loop-overrun alert has to see driveTeleop() too, not only robotPeriodic(). */
    @Test
    void theWholeLoopIsTimed() throws IOException {
        calls("loopFunc", "super.loopFunc()");
        calls("loopFunc", "m_robotContainer.recordLoopTime(");
        assertEquals(false, body("robotPeriodic").contains("recordLoopTime"), "that would time only a part of the loop");
    }

    @Test
    void whatRanBeforeIsStopped() throws IOException {
        calls("disabledInit", "m_robotContainer.setDisabled()");
        calls("teleopInit", "m_autonomousCommand.cancel()");
        calls("testInit", "CommandScheduler.getInstance().cancelAll()");
        calls("testExit", "m_robotContainer.stopSysId()");
    }
}
