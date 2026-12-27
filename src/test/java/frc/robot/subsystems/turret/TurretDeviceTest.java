package frc.robot.subsystems.turret;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.unmanaged.Unmanaged;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

import frc.robot.Constants;
import frc.robot.Constants.TurretConstants;
import frc.robot.hardware.Resolved;

/**
 * The TalonFX turret follows an aim that moves, also a slow one. The simulated controller runs in
 * real time and rounds what it is sent like the real one, so this finds what a calculation cannot.
 */
class TurretDeviceTest {

    private static TurretIOTalonFX io;
    private static TalonFX motor;

    @BeforeAll
    static void build() throws ReflectiveOperationException {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        io = new TurretIOTalonFX();
        var field = TurretIOTalonFX.class.getDeclaredField("motor");
        field.setAccessible(true);
        motor = (TalonFX) field.get(io);
        motor.getClosedLoopFeedForward().setUpdateFrequency(100.0);
    }

    /** One loop of the robot, as far as the turret needs it. */
    private static void loop(TurretIO.TurretIOInputs in, double degrees, double rps) throws InterruptedException {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        Unmanaged.feedEnable(100);
        io.updateInputs(in);
        io.setAngle(degrees, rps);
        Thread.sleep(20);
    }

    /** Every speed must reach the motor. A request carries volts in steps of 0.02, less than 3 degrees per second. */
    @Test
    void theFeedforwardFitsEverySpeed() throws InterruptedException {
        io.setGains(TurretConstants.kP, TurretConstants.kI, TurretConstants.kD, TurretConstants.kS, Resolved.Turret.kV());
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (double degPerSec : new double[] {5.0, 12.0, -18.0, 24.0, 40.0}) {
            double rps = degPerSec / 360.0;
            double expected = TurretConstants.kS * Math.signum(rps) + (Resolved.Turret.kV() + TurretConstants.kD) * rps;
            double sent = Double.NaN;
            for (int i = 0; i < 100 && !(Math.abs(sent - expected) < 0.021); i++) {
                loop(in, 0.0, rps);
                BaseStatusSignal.refreshAll(motor.getClosedLoopFeedForward());
                sent = motor.getClosedLoopFeedForward().getValueAsDouble();
            }
            assertEquals(expected, sent, 0.021, degPerSec + " degrees per second");
        }
    }

    /** With the gains of the template, scaled to this robot's motor and ratio, so that it holds for every robot. */
    @Test
    void theTurretStaysWithAnAimThatMoves() throws InterruptedException {
        double kV = Resolved.shipped().mechanism("Turret").kV().derived();
        io.setGains(20.0 * kV / 2.4, 0.0, 0.2 * kV / 2.4, 0.0, kV);
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (double degPerSec : new double[] {0.0, 12.0, -18.0, 40.0}) {
            double aim = -degPerSec;
            double behind = 0.0;
            int judged = 0;
            for (int i = 0; i < 175; i++) {
                boolean moving = i >= 75; // first go to the start
                aim += moving ? degPerSec * Constants.LOOP_PERIOD_SECS : 0.0;
                loop(in, aim, moving ? degPerSec / 360.0 : 0.0);
                if (i >= 125) {
                    behind += aim - (moving ? degPerSec * Constants.LOOP_PERIOD_SECS : 0.0) - in.positionDeg;
                    judged++;
                }
            }
            assertEquals(0.0, behind / judged, 2.0, degPerSec + " degrees per second, mean error in degrees");
        }
    }
}
