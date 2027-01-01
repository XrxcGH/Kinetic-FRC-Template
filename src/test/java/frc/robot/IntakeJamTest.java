package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.StatusCode;
import com.revrobotics.REVLibError;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;

import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.util.ConfigProblems;
import frc.robot.util.PhoenixUtil;
import frc.robot.util.SparkUtil;

/** The intake clears a jam by itself, but the operator always comes first. */
class IntakeJamTest {

    /** An intake whose roller is stuck while it is told to turn. */
    private static final class StuckIntake implements IntakeIO {
        double roller;

        @Override
        public void updateInputs(IntakeIOInputs in) {
            in.pivotConnected = in.rollerConnected = true;
            in.rollerStatorCurrentAmps = roller == 0.0 ? 0.0 : 500.0;
        }

        @Override public void setRoller(double dutyCycle) { roller = dutyCycle; }
    }

    @BeforeAll
    static void start() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
    }

    @AfterAll
    static void close() {
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    private static void loop(Intake intake) {
        SimHooks.stepTiming(Constants.LOOP_PERIOD_SECS);
        intake.periodic();
    }

    @Test
    void aNewCommandEndsTheBurstAtOnce() {
        for (double next : new double[] {0.0, -0.8}) {
            StuckIntake io = new StuckIntake();
            Intake intake = new Intake(io);
            intake.setRollerSpeed(0.8);
            for (int i = 0; i < 50 && !intake.isUnjamming(); i++) {
                loop(intake);
            }
            assertTrue(intake.isUnjamming());
            assertEquals(Constants.IntakeConstants.ROLLER_UNJAM_SPEED, io.roller, 1e-9);
            intake.setRollerSpeed(next);
            loop(intake);
            assertEquals(next, io.roller, 1e-9);
            assertFalse(intake.isUnjamming());
        }
    }

    /** It answers, but it runs without its current limit: somebody has to know. */
    @Test
    void aMotorThatRefusesItsSettingsIsRemembered() {
        assertTrue(PhoenixUtil.tryUntilOk(2, "Test motor", () -> StatusCode.OK));
        assertTrue(SparkUtil.tryUntilOk(2, "Test motor", () -> REVLibError.kOk));
        assertFalse(ConfigProblems.any());
        int[] tries = {0};
        assertTrue(PhoenixUtil.tryUntilOk(2, "Test motor", () -> ++tries[0] < 9 ? StatusCode.TxFailed : StatusCode.OK),
            "the simulated bus may come up late");
        assertFalse(ConfigProblems.any());
        assertFalse(PhoenixUtil.tryUntilOk(2, "Test motor", () -> StatusCode.RxTimeout));
        assertTrue(ConfigProblems.any());
    }
}
