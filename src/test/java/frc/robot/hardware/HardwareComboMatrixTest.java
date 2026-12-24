package frc.robot.hardware;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;

import org.junit.jupiter.api.Test;

import frc.robot.Constants.LoggingConstants.Mode;
import frc.robot.hardware.BackendChoice.GyroIoKind;
import frc.robot.hardware.BackendChoice.MechanismIoKind;
import frc.robot.hardware.BackendChoice.ModuleIoKind;
import frc.robot.hardware.BackendChoice.VisionIoKind;
import frc.robot.hardware.Derived.EncoderMode;
import frc.robot.hardware.HardwareSelection.SwerveInputs;
import frc.robot.hardware.HardwareValidation.Problem;
import frc.robot.hardware.HardwareValidation.Result;

/**
 * The factory half of the combo matrix (design 7.1): for every hardware
 * combination that validates, the IO {@link BackendChoice} picks matches the
 * backend tables, and a combination whose IO is not built yet is refused at
 * boot instead of failing at construction. The validation half is
 * {@code HardwareValidationTest.everyComboValidatesAndPassingCombosResolveCleanly}.
 *
 * <p>Pure data: no IO is constructed and no vendor class is loaded.
 */
class HardwareComboMatrixTest {

    private static HardwareSelection.Builder base() {
        HardwareSelection.Builder b = ReferenceRobot.selection().toBuilder();
        b.vendorLibraries = EnumSet.allOf(VendorLibrary.class);
        return b;
    }

    private static String dump(List<Problem> ps) {
        return ps.stream().map(Problem::toString).collect(Collectors.joining("\n"));
    }

    private static Set<String> fields(List<Problem> ps) {
        return ps.stream().map(Problem::field).collect(Collectors.toSet());
    }

    @Test
    void theHardwareInConstantsIsBuildable() {
        List<Problem> notYet = BackendChoice.notBuiltYet(HardwareSelection.shipped());
        assertTrue(notYet.isEmpty(), "the hardware in Constants must be buildable:\n" + dump(notYet));
    }

    @Test
    void theReferenceRobotGetsItsIos() {
        HardwareSelection s = ReferenceRobot.selection();
        assertEquals(ModuleIoKind.TALONFX, BackendChoice.module(Mode.REAL, s));
        assertEquals(GyroIoKind.PIGEON2, BackendChoice.gyro(Mode.REAL, s));
        assertEquals(VisionIoKind.LIMELIGHT, BackendChoice.vision(Mode.REAL, s.vision()));
    }

    @Test
    void everyValidSwerveComboGetsTheIoTheTableNames() {
        int buildable = 0;
        int refused = 0;
        List<String> problems = new ArrayList<>();
        for (Motor drive : Motor.values()) {
            for (Motor steer : Motor.values()) {
                for (SwerveModule module : SwerveModule.values()) {
                    for (ModuleRatio ratio : ModuleRatio.values()) {
                        for (AbsEncoder enc : AbsEncoder.values()) {
                            for (Gyro gyro : Gyro.values()) {
                                for (boolean pro : new boolean[] {false, true}) {
                                    HardwareSelection.Builder b = base();
                                    b.driveMotor = drive;
                                    b.steerMotor = steer;
                                    b.swerveModule = module;
                                    b.moduleRatio = ratio;
                                    b.absEncoder = enc;
                                    b.gyro = gyro;
                                    b.phoenixPro = pro;
                                    // The drive kV is typed: a kV never derives (U6).
                                    b.swerve = SwerveInputs.allAuto(0.62865, 0.62865, 68.0, 0.85, 0.85)
                                        .withDriveKv(0.1)
                                        .withDriveGearRatio(ratio == ModuleRatio.CUSTOM ? 6.0 : Double.NaN)
                                        .withTurnGearRatio(Double.isFinite(module.steerRatio()) ? Double.NaN : 20.0)
                                        .withWheelDiameterMeters(
                                            Double.isFinite(module.nominalWheelDiameterMeters()) ? Double.NaN : 0.1)
                                        .withRobotMoi(6.0);
                                    HardwareSelection s = b.build();
                                    Result r = HardwareValidation.check(s, List.of(), true);
                                    if (r.hasErrors()) {
                                        continue;
                                    }
                                    String name = drive + "/" + steer + "/" + module + "/" + ratio + "/" + enc
                                        + "/" + gyro + "/pro=" + pro;
                                    check(s, name, problems);
                                    if (BackendChoice.notBuiltYet(s).isEmpty()) {
                                        buildable++;
                                    } else {
                                        refused++;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        assertTrue(problems.isEmpty(), problems.size() + " problems, first ones:\n"
            + String.join("\n", problems.subList(0, Math.min(20, problems.size()))));
        assertTrue(buildable > 50, "only " + buildable + " buildable swerve combinations");
        assertTrue(refused > 0, "no combination was refused as not built yet; the Flex and ADIS cases should be");
    }

    /** One valid combination: the choice in every mode, and the not-built-yet list. */
    private static void check(HardwareSelection s, String name, List<String> problems) {
        Motor steer = Derived.steerMotor(s);
        EncoderMode mode = Derived.encoderMode(Derived.absEncoder(s), steer, s.phoenixPro());
        boolean talon = s.driveMotor().controller() == Controller.TALONFX;

        ModuleIoKind real = BackendChoice.module(Mode.REAL, s);
        if (real != (talon ? ModuleIoKind.TALONFX : ModuleIoKind.SPARK)) {
            problems.add(name + ": module IO " + real);
        }
        // The steer side must be the IO's family too (validation refuses a mix).
        if ((steer.controller() == Controller.TALONFX) != talon) {
            problems.add(name + ": steer " + steer + " is not on the module IO's controller family");
        }
        Set<EncoderMode> allowed = talon
            ? EnumSet.of(s.phoenixPro() ? EncoderMode.FUSED_CANCODER : EncoderMode.REMOTE_CANCODER)
            : EnumSet.of(EncoderMode.SEEDED_CANCODER, EncoderMode.SPARK_DATA_PORT);
        if (!allowed.contains(mode)) {
            problems.add(name + ": encoder mode " + mode + " with module IO " + real);
        }
        if (BackendChoice.module(Mode.SIM, s) != ModuleIoKind.SIM) {
            problems.add(name + ": SIM module IO is not the physics sim");
        }
        if (BackendChoice.module(Mode.REPLAY, s) != ModuleIoKind.NO_OP) {
            problems.add(name + ": REPLAY module IO is not the no-op");
        }

        GyroIoKind gyro = BackendChoice.gyro(Mode.REAL, s);
        GyroIoKind expectedGyro;
        switch (s.gyro()) {
            case PIGEON2: expectedGyro = GyroIoKind.PIGEON2; break;
            case ADIS16470: expectedGyro = GyroIoKind.ADIS16470; break;
            case ADIS16448: expectedGyro = GyroIoKind.ADIS16448; break;
            case NAVX: expectedGyro = GyroIoKind.NAVX; break;
            default: expectedGyro = GyroIoKind.NO_OP; break;
        }
        if (gyro != expectedGyro) {
            problems.add(name + ": gyro IO " + gyro);
        }
        if (BackendChoice.gyro(Mode.SIM, s) != GyroIoKind.NO_OP || BackendChoice.gyro(Mode.REPLAY, s) != GyroIoKind.NO_OP) {
            problems.add(name + ": SIM or REPLAY gyro is not the no-op");
        }

        Set<String> notYet = fields(BackendChoice.notBuiltYet(s));
        Set<String> expected = new java.util.HashSet<>();
        if (s.driveMotor().controller() == Controller.SPARK_FLEX) {
            expected.add("Hardware.DRIVE_MOTOR");
        }
        if (steer.controller() == Controller.SPARK_FLEX) {
            expected.add("Hardware.STEER_MOTOR");
        }
        if (mode == EncoderMode.SPARK_DATA_PORT) {
            expected.add("Hardware.ABS_ENCODER");
        }
        if (s.gyro() == Gyro.ADIS16470 || s.gyro() == Gyro.ADIS16448 || s.gyro() == Gyro.NAVX) {
            expected.add("Hardware.GYRO");
        }
        if (!notYet.equals(expected)) {
            problems.add(name + ": not built yet " + notYet + ", expected " + expected);
        }
    }

    @Test
    void everyMechanismMotorGetsItsFamilysIo() {
        for (Motor m : Motor.values()) {
            if (m == Motor.AUTO) {
                continue;
            }
            MechanismIoKind expected = m.controller() == Controller.TALONFX ? MechanismIoKind.TALONFX
                : MechanismIoKind.SPARK;
            assertEquals(expected, BackendChoice.mechanism(Mode.REAL, m, "ArmConstants.MOTOR"), m.name());
            assertEquals(expected, BackendChoice.mechanism(Mode.SIM, m, "ArmConstants.MOTOR"),
                m.name() + ": SIM builds the same vendor IO as REAL (both carry their own physics)");
            assertEquals(MechanismIoKind.NO_OP, BackendChoice.mechanism(Mode.REPLAY, m, "ArmConstants.MOTOR"));

            HardwareSelection.Builder b = base();
            b.allMechanisms(m);
            HardwareSelection s = b.build();
            Set<String> notYet = fields(BackendChoice.notBuiltYet(s));
            if (m.controller() == Controller.SPARK_FLEX) {
                assertTrue(notYet.contains("ArmConstants.MOTOR") && notYet.contains("IntakeConstants.ROLLER_MOTOR"),
                    m + " must be refused until the SPARK Flex IO exists: " + notYet);
            } else {
                assertTrue(notYet.isEmpty(), m + " must be buildable: " + notYet);
            }
        }
    }

    @Test
    void visionFollowsTheBackendAndReplayIsTheNoOp() {
        for (Mode mode : new Mode[] {Mode.REAL, Mode.SIM}) {
            assertEquals(VisionIoKind.LIMELIGHT, BackendChoice.vision(mode, VisionBackend.LIMELIGHT));
            assertEquals(VisionIoKind.PHOTONVISION, BackendChoice.vision(mode, VisionBackend.PHOTONVISION));
            assertEquals(VisionIoKind.NO_OP, BackendChoice.vision(mode, VisionBackend.NONE));
        }
        for (VisionBackend v : VisionBackend.values()) {
            assertEquals(VisionIoKind.NO_OP, BackendChoice.vision(Mode.REPLAY, v));
        }
    }

    @Test
    void electronicsWithoutAnIoYetAreRefused() {
        for (LedBackend leds : LedBackend.values()) {
            HardwareSelection.Builder b = base();
            b.leds = leds;
            assertEquals(leds == LedBackend.ADDRESSABLE, fields(BackendChoice.notBuiltYet(b.build())).contains("Hardware.LEDS"),
                "LEDS = " + leds);
        }
        for (PowerBackend power : PowerBackend.values()) {
            HardwareSelection.Builder b = base();
            b.power = power;
            assertEquals(power != PowerBackend.NONE,
                fields(BackendChoice.notBuiltYet(b.build())).contains("Hardware.POWER"), "POWER = " + power);
        }
        for (GamePieceSensor sensor : GamePieceSensor.values()) {
            HardwareSelection.Builder b = base();
            b.gamePieceSensor = sensor;
            assertEquals(sensor != GamePieceSensor.NONE,
                fields(BackendChoice.notBuiltYet(b.build())).contains("Hardware.GAME_PIECE_SENSOR"),
                "GAME_PIECE_SENSOR = " + sensor);
        }
    }

    @Test
    void anIntakeOnTwoControllerFamiliesIsRefused() {
        HardwareSelection.Builder b = base();
        b.mechanism("IntakeRoller", m -> m.withMotor(Motor.NEO));
        Result r = HardwareValidation.check(b.build());
        assertTrue(fields(r.errors()).contains("IntakeConstants.ROLLER_MOTOR"), dump(r.problems()));

        HardwareSelection.Builder same = base();
        same.mechanism("IntakeRoller", m -> m.withMotor(Motor.KRAKEN_X44));
        assertFalse(fields(HardwareValidation.check(same.build()).errors()).contains("IntakeConstants.ROLLER_MOTOR"));
    }
}
