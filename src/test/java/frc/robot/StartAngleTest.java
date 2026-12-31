package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.function.DoubleSupplier;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.WristConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIONeo;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIONeo;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristIO;
import frc.robot.subsystems.wrist.WristIONeo;
import frc.robot.subsystems.wrist.WristIOTalonFX;

/**
 * A simulated mechanism that rests at its start angle reads that angle, with either motor
 * maker. With a start angle of 0 this proves little, so build.yml runs it with another one.
 */
class StartAngleTest {

    @BeforeAll
    static void build() { assertTrue(HAL.initialize(500, 0)); }

    /** The simulated controllers answer in real time: half a second, and up to 5 s on a busy computer. */
    private static void read(Runnable update, DoubleSupplier angle, double start) throws InterruptedException {
        for (int i = 0; i < 250 && (i < 25 || Math.abs(angle.getAsDouble() - start) > 1.0); i++) {
            update.run();
            Thread.sleep(20);
        }
    }

    @Test
    void theArm() throws InterruptedException {
        for (ArmIO io : new ArmIO[] {new ArmIOTalonFX(), new ArmIONeo()}) {
            ArmIO.ArmIOInputs in = new ArmIO.ArmIOInputs();
            read(() -> io.updateInputs(in), () -> in.positionDeg, ArmConstants.START_ANGLE);
            assertEquals(ArmConstants.START_ANGLE, in.positionDeg, 1.0, io.getClass().getSimpleName());
        }
    }

    @Test
    void theWrist() throws InterruptedException {
        for (WristIO io : new WristIO[] {new WristIOTalonFX(), new WristIONeo()}) {
            WristIO.WristIOInputs in = new WristIO.WristIOInputs();
            read(() -> io.updateInputs(in), () -> in.positionDeg, WristConstants.START_ANGLE);
            assertEquals(WristConstants.START_ANGLE, in.positionDeg, 1.0, io.getClass().getSimpleName());
        }
    }

    @Test
    void theIntake() throws InterruptedException {
        for (IntakeIO io : new IntakeIO[] {new IntakeIOTalonFX(), new IntakeIONeo()}) {
            IntakeIO.IntakeIOInputs in = new IntakeIO.IntakeIOInputs();
            read(() -> io.updateInputs(in), () -> in.pivotPositionDeg, IntakeConstants.PIVOT_START_ANGLE);
            assertEquals(IntakeConstants.PIVOT_START_ANGLE, in.pivotPositionDeg, 1.0, io.getClass().getSimpleName());
        }
    }

    /** A limit switch says that the arm or the wrist is at its start: it knows where it is again. */
    @Test
    void aSensorCanSetTheZeroAgain() {
        double[] at = {0.0};
        Arm arm = new Arm(new ArmIO() {
            @Override
            public void updateInputs(ArmIOInputs in) {
                in.connected = true;
                in.noZeroAtBoot = true;
                in.positionDeg = at[0];
            }

            @Override public void resetPosition(double degrees) { at[0] = degrees; }
        });
        Wrist wrist = new Wrist(new WristIO() {
            @Override
            public void updateInputs(WristIOInputs in) {
                in.connected = true;
                in.noZeroAtBoot = true;
                in.positionDeg = at[0];
            }

            @Override public void resetPosition(double degrees) { at[0] = degrees; }
        });
        at[0] = 77.0;
        arm.periodic();
        assertTrue(arm.isZeroLost());
        arm.setAngle(ArmConstants.MAX_ANGLE); // it must not go on to where it was sent with the wrong count
        arm.resetEncoder();
        for (int i = 0; i < 10; i++) {
            arm.periodic();
        }
        assertFalse(arm.isZeroLost());
        assertEquals(ArmConstants.START_ANGLE, at[0]);
        assertEquals(ArmConstants.START_ANGLE, arm.getTargetDegrees());

        at[0] = 77.0;
        wrist.periodic();
        assertTrue(wrist.isZeroLost());
        wrist.setAngle(WristConstants.MAX_ANGLE);
        wrist.resetEncoder();
        for (int i = 0; i < 10; i++) {
            wrist.periodic();
        }
        assertFalse(wrist.isZeroLost());
        assertEquals(WristConstants.START_ANGLE, at[0]);
        assertEquals(WristConstants.START_ANGLE, wrist.getTargetDegrees());
    }
}