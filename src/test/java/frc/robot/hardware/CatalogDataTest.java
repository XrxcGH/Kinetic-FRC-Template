package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.junit.jupiter.api.Test;

/**
 * Pins the hardware catalogs (frc.robot.hardware) to their sources: WPILib's
 * DCMotor dyno curves, the swerve makers' tooth counts, and the pairing rules
 * that validation relies on. Pure data; nothing here touches the HAL.
 */
class CatalogDataTest {

    private static final double EPS = 1e-6;

    @Test
    void motorFreeSpeedsAreWpilibsDynoCurves() {
        // rpm, stall torque (N m), stall current (A), from WPILib 2026's DCMotor factories (the
        // Kraken X60 and X44 rows differ from WPILib 2027's). NEO 2.0
        // has no 2026 factory; its row is WPILib 2027's getNeo2, typed in Motor.neo2.
        Map<Motor, double[]> expected = Map.of(
            Motor.KRAKEN_X60, new double[] {6000, 7.09, 366.0},
            Motor.KRAKEN_X44, new double[] {7758, 4.11, 279.0},
            Motor.FALCON_500, new double[] {6380, 4.69, 257.0},
            Motor.NEO, new double[] {5676, 2.6, 105.0},
            Motor.NEO_2, new double[] {5676, 3.75, 150.0},
            Motor.NEO_VORTEX, new double[] {6784, 3.60, 211.0},
            Motor.NEO_550, new double[] {11000, 0.97, 100.0});
        for (Map.Entry<Motor, double[]> e : expected.entrySet()) {
            Motor m = e.getKey();
            assertEquals(e.getValue()[0], m.freeSpeedRpm(false), 0.5, m + " free speed");
            assertEquals(e.getValue()[1], m.dcMotor(1, false).stallTorqueNewtonMeters, 1e-3, m + " stall torque");
            assertEquals(e.getValue()[2], m.dcMotor(1, false).stallCurrentAmps, 1e-3, m + " stall current");
        }
        assertEquals(expected.size() + 1, Motor.values().length, "a new motor needs a row above");
    }

    @Test
    void focCurvesExistOnlyForTalonFxMotors() {
        for (Motor m : Motor.values()) {
            if (m == Motor.AUTO) {
                continue;
            }
            assertEquals(m.controller() == Controller.TALONFX, m.hasFoc(), m + " FOC curve");
            if (!m.hasFoc()) {
                assertEquals(m.freeSpeedRpm(false), m.freeSpeedRpm(true), EPS,
                    m + " asked for FOC must fall back to its only curve");
            }
        }
        assertEquals(5800, Motor.KRAKEN_X60.freeSpeedRpm(true), 0.5);
        assertEquals(7368, Motor.KRAKEN_X44.freeSpeedRpm(true), 0.5);
        assertEquals(6080, Motor.FALCON_500.freeSpeedRpm(true), 0.5);
    }

    @Test
    void controllersFollowTheMotor() {
        assertEquals(Controller.TALONFX, Motor.KRAKEN_X60.controller());
        assertEquals(Controller.TALONFX, Motor.KRAKEN_X44.controller());
        assertEquals(Controller.TALONFX, Motor.FALCON_500.controller());
        assertEquals(Controller.SPARK_MAX, Motor.NEO.controller());
        assertEquals(Controller.SPARK_MAX, Motor.NEO_2.controller());
        assertEquals(Controller.SPARK_FLEX, Motor.NEO_VORTEX.controller());
        assertEquals(Controller.SPARK_MAX, Motor.NEO_550.controller());
        assertNull(Motor.AUTO.controller());
        assertEquals(VendorLibrary.PHOENIX6, Controller.TALONFX.library());
        assertEquals(VendorLibrary.REVLIB, Controller.SPARK_MAX.library());
        assertEquals(VendorLibrary.REVLIB, Controller.SPARK_FLEX.library());
    }

    @Test
    void pathPlannerMotorNamesAreTheGuiSpellings() {
        assertEquals("krakenX60", Motor.KRAKEN_X60.pathPlannerName(false));
        assertEquals("krakenX60FOC", Motor.KRAKEN_X60.pathPlannerName(true));
        assertEquals("falcon500", Motor.FALCON_500.pathPlannerName(false));
        assertEquals("falcon500FOC", Motor.FALCON_500.pathPlannerName(true));
        assertEquals("NEO", Motor.NEO.pathPlannerName(false));
        assertEquals("vortex", Motor.NEO_VORTEX.pathPlannerName(false));
        assertNull(Motor.KRAKEN_X44.pathPlannerName(false));
        assertNull(Motor.NEO_2.pathPlannerName(false));
        assertNull(Motor.NEO_550.pathPlannerName(false));
    }

    @Test
    void currentLimitTableKeepsTheTemplateDefaults() {
        // The values the template typed before they became AUTO: 90 A Kraken stator drive
        // (DRIVE_STATOR_CURRENT_LIMIT), 40 A steer, 60 A NEO drive (DRIVE_CURRENT_LIMIT_NEO),
        // live ceilings 120 A and 80 A (Swerve.java), steer range top 60 A.
        assertEquals(90.0, Motor.KRAKEN_X60.currentLimits().swerveDrive());
        assertEquals(120.0, Motor.KRAKEN_X60.currentLimits().swerveDriveCeiling());
        assertEquals(40.0, Motor.KRAKEN_X60.currentLimits().swerveSteer());
        assertEquals(60.0, Motor.KRAKEN_X60.currentLimits().swerveSteerCeiling());
        assertEquals(60.0, Motor.NEO.currentLimits().swerveDrive());
        assertEquals(80.0, Motor.NEO.currentLimits().swerveDriveCeiling());
        assertEquals(40.0, Motor.KRAKEN_X60.currentLimits().mechanismSupply());
        assertEquals(60.0, Motor.KRAKEN_X60.currentLimits().mechanismStator());
        assertEquals(20.0, Motor.NEO_550.currentLimits().swerveSteer());
        assertEquals(20.0, Motor.NEO_550.currentLimits().mechanismSupply());
        assertEquals(30.0, Motor.NEO_550.currentLimits().mechanismCeiling());
        assertFalse(Motor.NEO_550.isDriveMotor(), "a NEO 550 is not a drive motor");
        for (Motor m : Motor.values()) {
            if (m == Motor.AUTO) {
                continue;
            }
            Motor.CurrentLimits c = m.currentLimits();
            if (m.isDriveMotor()) {
                assertTrue(c.swerveDrive() <= c.swerveDriveCeiling(), m + " drive default under its ceiling");
            }
            assertTrue(c.swerveSteer() <= c.swerveSteerCeiling(), m + " steer default under its ceiling");
            assertTrue(Double.isNaN(c.mechanismCeiling()) || c.mechanismSupply() <= c.mechanismCeiling(),
                m + " mechanism default under its ceiling");
            assertTrue(Double.isFinite(c.mechanismSupply()) && Double.isFinite(c.mechanismStator()),
                m + " mechanism defaults are finite, so the shared live keys keep a default");
        }
    }

    @Test
    void sdsRatiosAreTheirToothCounts() {
        assertEquals(8.142857, ModuleRatio.L1.reduction(), 1e-6);
        assertEquals(6.746032, ModuleRatio.L2.reduction(), 1e-6);
        assertEquals(6.122449, ModuleRatio.L3.reduction(), 1e-6);
        assertEquals(7.125, ModuleRatio.L1_PLUS.reduction(), 1e-9);
        assertEquals(5.902778, ModuleRatio.L2_PLUS.reduction(), 1e-6);
        assertEquals(5.357143, ModuleRatio.L3_PLUS.reduction(), 1e-6);
        // The shipped SwerveConstants.DRIVE_GEAR_RATIO is L3+.
        assertEquals(5.357142857142857, ModuleRatio.L3_PLUS.reduction(), 1e-12);
        assertEquals(7.03125, ModuleRatio.R1.reduction(), 1e-9);
        assertEquals(6.026786, ModuleRatio.R2.reduction(), 1e-6);
        assertEquals(5.273438, ModuleRatio.R3.reduction(), 1e-6);
    }

    @Test
    void maxSwerveRatiosMatchRevsFormula() {
        assertEquals(5.5, ModuleRatio.MAXSWERVE_12T.reduction(), 1e-9);
        assertEquals(5.076923, ModuleRatio.MAXSWERVE_13T.reduction(), 1e-6);
        assertEquals(4.714286, ModuleRatio.MAXSWERVE_14T.reduction(), 1e-6);
    }

    @Test
    void everyCatalogRatioBelongsToAModuleAndOnlyCustomIsNaN() {
        for (ModuleRatio r : ModuleRatio.values()) {
            if (r == ModuleRatio.CUSTOM) {
                assertTrue(Double.isNaN(r.reduction()));
                assertEquals(SwerveModule.values().length, r.modules().size(), "CUSTOM fits every module");
                continue;
            }
            assertTrue(r.reduction() > 1.0, r + " is a reduction");
            assertFalse(r.modules().isEmpty(), r + " belongs to no module");
        }
        assertEquals(Set.of(SwerveModule.SDS_MK5N, SwerveModule.SDS_MK5I), ModuleRatio.R2.modules());
    }

    @Test
    void modulePresetsSupplyOnlyConfirmedValues() {
        List<String> problems = new ArrayList<>();
        for (SwerveModule m : SwerveModule.values()) {
            boolean steerConfirmed = m.steerRatioStatus() == SwerveModule.DataStatus.CONFIRMED;
            if (steerConfirmed != Double.isFinite(m.steerRatio())) {
                problems.add(m + ": a steer ratio is supplied exactly when it is CONFIRMED");
            }
            boolean wheelConfirmed = m.wheelStatus() == SwerveModule.DataStatus.CONFIRMED;
            if (wheelConfirmed != Double.isFinite(m.nominalWheelDiameterMeters())) {
                problems.add(m + ": a wheel diameter is supplied exactly when it is CONFIRMED");
            }
            if (!m.ratios().contains(ModuleRatio.CUSTOM)) {
                problems.add(m + ": CUSTOM must always be allowed");
            }
        }
        assertTrue(problems.isEmpty(), String.join("\n", problems));

        assertEquals(150.0 / 7.0, SwerveModule.SDS_MK4I.steerRatio(), EPS);
        assertEquals(18.75, SwerveModule.SDS_MK4N.steerRatio(), EPS);
        assertEquals(287.0 / 11.0, SwerveModule.SDS_MK5N.steerRatio(), EPS);
        assertEquals(0.1016, SwerveModule.SDS_MK4I.nominalWheelDiameterMeters(), EPS);
        assertEquals(0.0762, SwerveModule.REV_MAXSWERVE.nominalWheelDiameterMeters(), EPS);
        // Per the design (9.8), WCP and Thrifty run as CUSTOM until their tooth counts are checked.
        for (SwerveModule m : new SwerveModule[] {SwerveModule.WCP_SWERVE_X, SwerveModule.WCP_SWERVE_X_FLIPPED,
                SwerveModule.WCP_SWERVE_X2, SwerveModule.WCP_SWERVE_XS, SwerveModule.WCP_SWERVE_X2S,
                SwerveModule.THRIFTY, SwerveModule.CUSTOM}) {
            assertFalse(m.hasCatalogRatios(), m + " must be CUSTOM-only");
        }
    }

    @Test
    void noPresetSuppliesAMotorInversion() {
        // Only a cross-check value exists, and only where one is known.
        for (SwerveModule m : SwerveModule.values()) {
            if (m == SwerveModule.SDS_MK4I) {
                assertEquals(Boolean.TRUE, m.expectedSteerInverted());
            } else {
                assertNull(m.expectedSteerInverted(), m + " has no known steer inversion");
            }
        }
        assertTrue(SwerveModule.REV_MAXSWERVE.absEncoderInverted(), "MAXSwerve's encoder reads inverted");
    }

    @Test
    void defaultSteerAndEncoderFitTheirModule() {
        Motor[] drives = {Motor.KRAKEN_X60, Motor.KRAKEN_X44, Motor.FALCON_500, Motor.NEO, Motor.NEO_2,
            Motor.NEO_VORTEX};
        for (SwerveModule m : SwerveModule.values()) {
            for (Motor drive : drives) {
                Motor steer = m.defaultSteer(drive);
                assertNotNull(steer.controller(), m + " default steer for " + drive);
                assertTrue(m.holdsSteer(steer), m + " holds its own default steer motor " + steer);
            }
            if (m == SwerveModule.CUSTOM) {
                assertNull(m.defaultEncoder(), "CUSTOM types its encoder");
            } else {
                assertNotNull(m.defaultEncoder(), m + " default encoder");
                assertTrue(m.defaultEncoder() != AbsEncoder.AUTO && m.defaultEncoder() != AbsEncoder.NONE);
            }
        }
        assertEquals(Motor.KRAKEN_X60, SwerveModule.SDS_MK4I.defaultSteer(Motor.KRAKEN_X60));
        assertEquals(Motor.NEO, SwerveModule.SDS_MK4I.defaultSteer(Motor.NEO));
        assertEquals(Motor.NEO_550, SwerveModule.REV_MAXSWERVE.defaultSteer(Motor.NEO));
        assertEquals(AbsEncoder.SPARK_DATA_PORT, SwerveModule.REV_MAXSWERVE.defaultEncoder());
        assertFalse(SwerveModule.REV_MAXSWERVE.holdsSteer(Motor.KRAKEN_X60));
        assertFalse(SwerveModule.SDS_MK4I.holdsDrive(Motor.NEO_550));
    }

    @Test
    void electronicsCatalogsCarryTheirRules() {
        assertFalse(VisionBackend.LIMELIGHT.trustsTheta(), "Limelight never trusts theta (MegaTag2 loop)");
        assertTrue(VisionBackend.PHOTONVISION.trustsTheta());
        assertFalse(VisionBackend.NONE.trustsTheta());
        assertTrue(VisionBackend.LIMELIGHT.hasCameraStreams());
        assertEquals(VendorLibrary.PHOTONLIB, VisionBackend.PHOTONVISION.library());
        assertNull(VisionBackend.LIMELIGHT.library(), "LimelightHelpers is vendored");

        assertEquals(8, LedBackend.CANDLE.onboardLeds());
        assertEquals(0, LedBackend.ADDRESSABLE.onboardLeds());
        assertEquals(VendorLibrary.PHOENIX6, LedBackend.CANDLE.library());

        assertTrue(Gyro.PIGEON2.highRate());
        assertEquals(VendorLibrary.PHOENIX6, Gyro.PIGEON2.library());
        for (Gyro g : new Gyro[] {Gyro.ADIS16470, Gyro.ADIS16448, Gyro.NAVX, Gyro.NONE}) {
            assertFalse(g.highRate(), g + " samples once per loop");
        }
        assertNull(Gyro.ADIS16470.library(), "the ADIS IMUs are built into WPILib");
        assertNull(Gyro.ADIS16448.library(), "the ADIS IMUs are built into WPILib");
        assertEquals(VendorLibrary.STUDICA, Gyro.NAVX.library());
        assertNull(Gyro.NONE.library());

        assertNull(PowerBackend.NONE.moduleType());
        assertNotNull(PowerBackend.REV_PDH.moduleType());
        assertNotNull(PowerBackend.CTRE_PDP.moduleType());

        assertEquals(VendorLibrary.PHOENIX6, GamePieceSensor.CANRANGE.library());
        assertNull(GamePieceSensor.DIO_BEAM_BREAK.library());
        assertEquals(VendorLibrary.PHOENIX6, AbsEncoder.CANCODER.library());
        assertEquals(VendorLibrary.REVLIB, AbsEncoder.SPARK_DATA_PORT.library());
    }

    @Test
    void catalogsImportNoVendor() throws Exception {
        Path dir = Path.of("src/main/java/frc/robot/hardware");
        List<String> problems = new ArrayList<>();
        try (var files = Files.list(dir)) {
            for (Path f : (Iterable<Path>) files::iterator) {
                if (!f.toString().endsWith(".java")) {
                    continue;
                }
                for (String line : Files.readAllLines(f)) {
                    if (line.matches("^import (static )?(com\\.ctre|com\\.revrobotics|org\\.photonvision)\\..*")) {
                        problems.add(f.getFileName() + ": " + line);
                    }
                }
            }
        }
        assertTrue(problems.isEmpty(), "vendor imports in frc.robot.hardware:\n" + String.join("\n", problems));
    }
}
