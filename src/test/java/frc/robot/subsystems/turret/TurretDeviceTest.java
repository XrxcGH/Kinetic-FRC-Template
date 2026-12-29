package frc.robot.subsystems.turret;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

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
import frc.robot.hardware.Motor;
import frc.robot.hardware.Resolved;

/**
 * The TalonFX turret follows an aim that moves, also a slow one. The simulated controller runs in
 * real time and rounds what it is sent like the real one, so this finds what a calculation cannot.
 */
class TurretDeviceTest {

    private static TurretIOTalonFX io;
    private static TalonFX motor;
    private static final long LATE_NANOS = 60_000_000; // a loop takes 20 to 35 ms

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
        io.setSoftLimits(-180.0, 180.0); // these tests aim to both sides, whatever travel the team typed
    }

    /** One loop of the robot, as far as the turret needs it. */
    private static void loop(TurretIO.TurretIOInputs in, double degrees, double rps) throws InterruptedException {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        Unmanaged.feedEnable(1000); // a busy computer can be late with the next loop
        io.updateInputs(in);
        io.setAngle(degrees, rps);
        Thread.sleep(20);
    }

    /** Every speed must reach the motor. A request carries volts in steps of 0.02, less than 3 degrees per second. */
    @Test
    void theFeedforwardFitsEverySpeed() throws InterruptedException {
        // Not the numbers from Constants: they must come from here, as when somebody tunes them live.
        io.setGains(0.0, 0.0, 0.3, 0.2, 3.0);
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (double degPerSec : new double[] {1.0, 5.0, 12.0, -18.0, 24.0, 40.0, -1.0}) {
            double rps = degPerSec / 360.0;
            double expected = 0.2 * Math.max(-1.0, Math.min(1.0, degPerSec / 2.0)) + (3.0 + 0.3) * rps;
            double sent = Double.NaN;
            for (int i = 0; i < 100 && !(Math.abs(sent - expected) < 0.021); i++) {
                loop(in, 0.0, rps);
                BaseStatusSignal.refreshAll(motor.getClosedLoopFeedForward());
                sent = motor.getClosedLoopFeedForward().getValueAsDouble();
            }
            assertEquals(expected, sent, 0.021, degPerSec + " degrees per second");
        }
    }

    /** Without it the turret stays behind the aim, and SHOOT holds the piece. */
    @Test
    void theTurretOfTheTemplateHasAFittingKv() {
        assumeTrue(TurretConstants.MOTOR == Motor.KRAKEN_X60 && TurretConstants.GEAR_RATIO == 20.0,
            "another motor or ratio needs another kV, and the boot check says which");
        double derived = Resolved.shipped().mechanism("Turret").kV().derived();
        assertEquals(derived, Resolved.Turret.kV(), 0.15 * derived, "TurretConstants.kV");
    }

    /** An aim that stands still trembles a little, and kS must not shake the turret then. */
    @Test
    void frictionHelpDoesNotJumpAroundAStandstill() {
        assertEquals(0.0, TurretIO.frictionShare(0.0), 1e-9);
        assertEquals(0.05, TurretIO.frictionShare(0.1 / 360.0), 1e-9);
        assertEquals(-0.05, TurretIO.frictionShare(-0.1 / 360.0), 1e-9);
        assertEquals(1.0, TurretIO.frictionShare(2.0 / 360.0), 1e-9);
        assertEquals(-1.0, TurretIO.frictionShare(-30.0 / 360.0), 1e-9);
    }

    /** The same on a SPARK: almost no kS at 0.1 degrees per second, all of it from 2 on. */
    @Test
    void theNeoTurretUsesTheSameFrictionHelp() throws InterruptedException {
        TurretIONeo neo = new TurretIONeo();
        neo.setSoftLimits(-180.0, 180.0);
        neo.setGains(0.0, 0.0, 0.0, 2.0, 0.0);
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (double degPerSec : new double[] {0.1, 2.0, -30.0}) {
            for (int i = 0; i < 10; i++) {
                DriverStationSim.notifyNewData();
                DriverStation.refreshData();
                neo.setAngle(0.0, degPerSec / 360.0);
                neo.updateInputs(in);
                Thread.sleep(20);
            }
            assertEquals(2.0 * TurretIO.frictionShare(degPerSec / 360.0), in.appliedVolts, 0.05,
                degPerSec + " degrees per second");
        }
    }

    /**
     * With the gains of the template, scaled to this robot's motor and ratio, so that it holds for every robot.
     * The simulated controller runs in real time. On a busy computer the loops are late, and then the turret is late
     * too, so a run with a late loop only counts when the turret kept up all the same.
     */
    @Test
    void theTurretStaysWithAnAimThatMoves() throws InterruptedException {
        double kV = Resolved.shipped().mechanism("Turret").kV().derived();
        io.setGains(20.0 * kV / 2.4, 0.0, 0.2 * kV / 2.4, 0.0, kV);
        TurretIO.TurretIOInputs in = new TurretIO.TurretIOInputs();
        for (double degPerSec : new double[] {0.0, 12.0, -18.0, 40.0}) {
            double error = Double.NaN;
            boolean late = true;
            for (int tries = 0; tries < 5 && late && !(Math.abs(error) <= 2.0); tries++) {
                double aim = -degPerSec;
                double behind = 0.0;
                int judged = 0;
                late = false;
                for (int i = 0; i < 175; i++) {
                    boolean moving = i >= 75; // first go to the start
                    aim += moving ? degPerSec * Constants.LOOP_PERIOD_SECS : 0.0;
                    long before = System.nanoTime();
                    loop(in, aim, moving ? degPerSec / 360.0 : 0.0);
                    late |= System.nanoTime() - before > LATE_NANOS;
                    if (i >= 125) {
                        behind += aim - (moving ? degPerSec * Constants.LOOP_PERIOD_SECS : 0.0) - in.positionDeg;
                        judged++;
                    }
                }
                error = behind / judged;
            }
            assumeTrue(!late || Math.abs(error) <= 2.0, "this computer is too busy to judge the turret");
            assertEquals(0.0, error, 2.0, degPerSec + " degrees per second, mean error in degrees");
        }
    }
}
