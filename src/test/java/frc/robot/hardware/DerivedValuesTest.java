package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import frc.robot.hardware.HardwareSelection.Quantity;
import frc.robot.hardware.HardwareSelection.SwerveInputs;
import frc.robot.hardware.Resolved.Source;

/**
 * The derivations against known module specs and the worked examples in the
 * backends design (section 2.4), all from WPILib 2026's dyno curves (Kraken
 * X60 at 6000 rpm, so the Kraken numbers sit about 1% below the design's,
 * which used the 2027 curve).
 */
class DerivedValuesTest {

    private static final double MPS = 1e-3;
    private static final double KV = 1e-4;
    private static final double FOUR_IN = 4.0 * 0.0254;
    private static final double THREE_IN = 3.0 * 0.0254;

    private static double speed(Motor m, boolean foc, ModuleRatio r, double d) {
        return Derived.maxLinearSpeedMps(m, foc, r.reduction(), d);
    }

    private static double kv(Motor m, boolean foc, ModuleRatio r) {
        return Derived.driveKv(m, foc, r.reduction());
    }

    @Test
    void mk4iL2OnKrakenX60() {
        assertEquals(6.746032, ModuleRatio.L2.reduction(), 1e-6);
        assertEquals(4.731, speed(Motor.KRAKEN_X60, false, ModuleRatio.L2, FOUR_IN), MPS);
        assertEquals(0.1288, kv(Motor.KRAKEN_X60, false, ModuleRatio.L2), KV);
    }

    @Test
    void theShippedL3PlusOnEveryDriveFamily() {
        assertEquals(5.958, speed(Motor.KRAKEN_X60, false, ModuleRatio.L3_PLUS, FOUR_IN), MPS);
        double derivedKv = kv(Motor.KRAKEN_X60, false, ModuleRatio.L3_PLUS);
        assertEquals(0.1023, derivedKv, KV);
        assertEquals(0.102, derivedKv, 0.102 * 0.01, "within 1% of the shipped SwerveConstants.DRIVE_kV");

        assertEquals(5.760, speed(Motor.KRAKEN_X60, true, ModuleRatio.L3_PLUS, FOUR_IN), MPS);
        assertEquals(0.1058, kv(Motor.KRAKEN_X60, true, ModuleRatio.L3_PLUS), KV);
        assertEquals(5.636, speed(Motor.NEO, false, ModuleRatio.L3_PLUS, FOUR_IN), MPS);
        assertEquals(0.1082, kv(Motor.NEO, false, ModuleRatio.L3_PLUS), KV);
        assertEquals(6.737, speed(Motor.NEO_VORTEX, false, ModuleRatio.L3_PLUS, FOUR_IN), MPS);
        assertEquals(0.0905, kv(Motor.NEO_VORTEX, false, ModuleRatio.L3_PLUS), KV);
    }

    @Test
    void otherModulesAndFamilies() {
        assertEquals(4.932, speed(Motor.NEO, false, ModuleRatio.L3, FOUR_IN), MPS);
        assertEquals(6.026786, ModuleRatio.R2.reduction(), 1e-6);
        assertEquals(5.296, speed(Motor.KRAKEN_X60, false, ModuleRatio.R2, FOUR_IN), MPS);
        assertEquals(4.714286, ModuleRatio.MAXSWERVE_14T.reduction(), 1e-6);
        assertEquals(4.804, speed(Motor.NEO, false, ModuleRatio.MAXSWERVE_14T, THREE_IN), MPS);
        assertEquals(0.0952, kv(Motor.NEO, false, ModuleRatio.MAXSWERVE_14T), KV);
    }

    @Test
    void focAppliesOnlyToTalonFxWithPhoenixPro() {
        assertTrue(Derived.usesFoc(true, Motor.KRAKEN_X60));
        assertTrue(!Derived.usesFoc(false, Motor.KRAKEN_X60));
        assertTrue(!Derived.usesFoc(true, Motor.NEO));
        assertTrue(!Derived.usesFoc(true, Motor.AUTO));
    }

    @Test
    void armOnKrakenX60() {
        assertEquals(600.0, Derived.outputFreeSpeed(Motor.KRAKEN_X60, false, 60.0, 360.0), 0.05);
        assertEquals(7.2, Derived.mechanismKv(Motor.KRAKEN_X60, false, 60.0), 1e-3);
    }

    @Test
    void elevatorOnKrakenX60() {
        assertEquals(24.44, Derived.outputFreeSpeed(Motor.KRAKEN_X60, false, 45.0, 11.0), 0.01);
        assertEquals(5.4, Derived.mechanismKv(Motor.KRAKEN_X60, false, 45.0), 1e-3);
    }

    @Test
    void otherShippedMechanismKvSeeds() {
        assertEquals(4.8, Derived.mechanismKv(Motor.KRAKEN_X60, false, 40.0), 0.005);    // wrist
        assertEquals(2.4, Derived.mechanismKv(Motor.KRAKEN_X60, false, 20.0), 0.005);    // turret
        assertEquals(0.12, Derived.mechanismKv(Motor.KRAKEN_X60, false, 1.0), 0.0005);   // shooter
        assertEquals(1800, Derived.outputFreeSpeed(Motor.KRAKEN_X60, false, 20.0, 360.0), 1.0);
    }

    @Test
    void armKgSuggestion() {
        assertEquals(0.221, Derived.kGSuggestion(Motor.KRAKEN_X60, false, 60.0, 1, 4.0, 0.2), 1e-3);
    }

    @Test
    void odometryRateFollowsTheBus() {
        assertEquals(100.0, Derived.odometryFrequencyHz(Motor.KRAKEN_X60, ""));
        assertEquals(250.0, Derived.odometryFrequencyHz(Motor.KRAKEN_X60, "canivore"));
        assertEquals(50.0, Derived.odometryFrequencyHz(Motor.NEO, "canivore"), 1e-9,
            "SPARK modules run at the main loop");
    }

    @Test
    void ledCountAddsTheControllersOwnLeds() {
        assertEquals(68, Derived.ledCount(LedBackend.CANDLE, 60));
        assertEquals(60, Derived.ledCount(LedBackend.ADDRESSABLE, 60));
        assertEquals(0, Derived.ledCount(LedBackend.NONE, 60));
    }

    @Test
    void robotMoiBoxEstimate() {
        assertEquals(8.19, Derived.robotMoiEstimate(68.0, 0.85, 0.85), 0.005);
    }

    @Test
    void encoderModeFollowsProAndTheSteerController() {
        assertEquals(Derived.EncoderMode.FUSED_CANCODER,
            Derived.encoderMode(AbsEncoder.CANCODER, Motor.KRAKEN_X60, true));
        assertEquals(Derived.EncoderMode.REMOTE_CANCODER,
            Derived.encoderMode(AbsEncoder.CANCODER, Motor.KRAKEN_X60, false));
        assertEquals(Derived.EncoderMode.SEEDED_CANCODER,
            Derived.encoderMode(AbsEncoder.CANCODER, Motor.NEO, true));
        assertEquals(Derived.EncoderMode.SPARK_DATA_PORT,
            Derived.encoderMode(AbsEncoder.SPARK_DATA_PORT, Motor.NEO_550, false));
    }

    /** The design's worked example (0.1): one line moves an MK4i L3+ Kraken drivetrain to NEOs. */
    @Test
    void theOneLineKrakenToNeoSwap() {
        HardwareSelection kraken = HardwareSelection.shipped().toBuilder().build();
        HardwareSelection.Builder b = kraken.toBuilder();
        b.swerve = SwerveInputs.allAuto(0.62865, 0.62865, 68.0, 0.85, 0.85);
        b.driveMotor = Motor.KRAKEN_X60;
        Resolved before = Resolved.of(b.build());
        b.driveMotor = Motor.NEO;
        Resolved after = Resolved.of(b.build());

        assertEquals(5.958, before.swerve().maxLinearSpeedMps().value(), MPS);
        assertEquals(5.636, after.swerve().maxLinearSpeedMps().value(), MPS);
        // U6: a kV is never derived. The seed moves with the motor, the value stays typed.
        assertEquals(Source.MISSING, before.swerve().driveKv().source());
        assertEquals(0.1023, before.swerve().driveKv().derived(), KV);
        assertEquals(0.1082, after.swerve().driveKv().derived(), KV);
        assertEquals(90.0, before.swerve().driveCurrentLimit().value());
        assertEquals(60.0, after.swerve().driveCurrentLimit().value());
        assertEquals(Motor.KRAKEN_X60, before.swerve().steerMotor(), "steering follows the drive (AUTO)");
        assertEquals(Motor.NEO, after.swerve().steerMotor());
        assertEquals(Derived.EncoderMode.REMOTE_CANCODER, before.swerve().encoderMode());
        assertEquals(Derived.EncoderMode.SEEDED_CANCODER, after.swerve().encoderMode());
        assertEquals(Source.DERIVED, after.swerve().driveGearRatio().source());
        assertEquals(0.0508, after.swerve().wheelRadiusMeters(), 1e-9);
        assertEquals(after.swerve().driveDcMotor(1).freeSpeedRadPerSec, Motor.NEO.dcMotor(1, false).freeSpeedRadPerSec, 1e-9);
    }

    @Test
    void mechanismsResolveFromTheirMotor() {
        HardwareSelection.Builder b = HardwareSelection.shipped().toBuilder();
        Resolved shipped = Resolved.of(b.build());
        Resolved.MechanismValues typedArm = shipped.mechanism("Arm");
        assertEquals(Source.TYPED, typedArm.kV().source(), "the shipped arm kV is typed");
        assertTrue(typedArm.kV().hasSeed(), "and the datasheet seed is printed beside it");
        assertEquals(7.2, typedArm.kV().derived(), 1e-3);
        assertFalse(typedArm.kV().disagrees(), "a kV is never held to a threshold");

        b.mechanism("Arm", m -> m.withTyped(Quantity.KV, Double.NaN)
            .withTyped(Quantity.CRUISE, Double.NaN).withTyped(Quantity.ACCELERATION, Double.NaN));
        b.mechanism("Elevator", m -> m.withTyped(Quantity.KV, Double.NaN));
        Resolved r = Resolved.of(b.build());
        Resolved.MechanismValues arm = r.mechanism("Arm");
        // U6: kV, cruise, and acceleration stay typed until tuning suggests them.
        assertEquals(Source.MISSING, arm.kV().source());
        assertEquals(7.2, arm.kV().derived(), 1e-3);
        assertEquals(Source.MISSING, arm.cruise().source());
        assertEquals(Source.MISSING, arm.acceleration().source());
        assertEquals(0.221, arm.kGSuggestion(), 1e-3, "4 kg arm, 0.4 m long, center of mass at 0.2 m");
        assertEquals(Source.MISSING, r.mechanism("Elevator").kV().source());
        assertEquals(5.4, r.mechanism("Elevator").kV().derived(), 1e-3);
        assertEquals(24.44, r.mechanism("Elevator").freeSpeed(), 0.01);
        assertEquals(2, r.mechanism("Elevator").dcMotor().stallCurrentAmps / Motor.KRAKEN_X60.dcMotor(1, false).stallCurrentAmps,
            1e-9, "the elevator's sim plant has two motors");

        b.allMechanisms(Motor.NEO);
        Resolved neo = Resolved.of(b.build());
        assertEquals(12.0 / (5676.0 / 60.0 / 60.0), neo.mechanism("Arm").kV().derived(), 1e-6);
    }

    /** The intake jam threshold follows the limit the roller runs, which a jam pins at. */
    @Test
    void theJamThresholdFollowsTheRollerMotor() {
        HardwareSelection.Builder b = HardwareSelection.shipped().toBuilder();
        b.mechanism("IntakeRoller", m -> m.withTyped(Quantity.STALL_CURRENT, Double.NaN)
            .withTyped(Quantity.SUPPLY_LIMIT, Double.NaN).withTyped(Quantity.STATOR_LIMIT, Double.NaN));
        Resolved kraken = Resolved.of(b.build());
        assertEquals(45.0, kraken.mechanism("IntakeRoller").stallCurrent().value(), 1e-9,
            "0.75 of the Kraken's 60 A stator limit: the old typed 45 A");
        assertEquals(Source.DERIVED, kraken.mechanism("IntakeRoller").stallCurrent().source());

        b.mechanism("IntakePivot", m -> m.withMotor(Motor.NEO));
        b.mechanism("IntakeRoller", m -> m.withMotor(Motor.NEO));
        assertEquals(30.0, Resolved.of(b.build()).mechanism("IntakeRoller").stallCurrent().value(), 1e-9,
            "0.75 of the NEO's 40 A smart limit (the supply field)");
        b.mechanism("IntakePivot", m -> m.withMotor(Motor.NEO_550));
        b.mechanism("IntakeRoller", m -> m.withMotor(Motor.NEO_550));
        assertEquals(15.0, Resolved.of(b.build()).mechanism("IntakeRoller").stallCurrent().value(), 1e-9);

        // A typed roller limit moves it too; a typed threshold wins.
        b.mechanism("IntakeRoller", m -> m.withTyped(Quantity.SUPPLY_LIMIT, 24.0));
        assertEquals(18.0, Resolved.of(b.build()).mechanism("IntakeRoller").stallCurrent().value(), 1e-9);
        b.mechanism("IntakeRoller", m -> m.withTyped(Quantity.STALL_CURRENT, 12.0));
        assertEquals(12.0, Resolved.of(b.build()).mechanism("IntakeRoller").stallCurrent().value(), 0.0);
    }
}
