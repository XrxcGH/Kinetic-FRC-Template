package frc.robot.hardware;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;

import frc.robot.hardware.HardwareSelection.MechanismInputs;
import frc.robot.hardware.HardwareSelection.Quantity;
import frc.robot.hardware.HardwareSelection.SwerveInputs;
import frc.robot.hardware.HardwareSelection.TypedField;

/**
 * One fixed robot for the hardware tests: Kraken X60 everywhere, SDS MK4i L3+,
 * a Pigeon 2, a CANdle, and a Limelight. The tests that expect exact numbers use
 * this robot and not {@code Constants}, so they keep passing when a team types
 * in its own hardware. Do not change it to match your robot.
 */
final class ReferenceRobot {
    private ReferenceRobot() {}

    private static final double AUTO = Double.NaN;

    // Built once: the tests that go through every combination ask for it 100,000 times.
    private static final HardwareSelection SELECTION = build();

    static HardwareSelection selection() { return SELECTION; }

    private static HardwareSelection build() {
        HardwareSelection.Builder b = HardwareSelection.shipped().toBuilder();
        b.driveMotor = Motor.KRAKEN_X60;
        b.steerMotor = Motor.AUTO;
        b.swerveModule = SwerveModule.SDS_MK4I;
        b.moduleRatio = ModuleRatio.L3_PLUS;
        b.absEncoder = AbsEncoder.AUTO;
        b.gyro = Gyro.PIGEON2;
        b.mechanismMotor = Motor.KRAKEN_X60;
        b.vision = VisionBackend.LIMELIGHT;
        b.leds = LedBackend.CANDLE;
        b.power = PowerBackend.NONE;
        b.gamePieceSensor = GamePieceSensor.NONE;
        b.canivoreName = "";
        b.phoenixPro = false;
        b.swerve = SwerveInputs.allAuto(0.62865, 0.62865, 68.0, 0.85, 0.85).withDriveKv(0.102);
        b.cameraNames = List.of("front");
        b.ledStripLength = 60;
        b.vendorLibraries = HardwareSelection.presentLibraries();

        mechanism(b, "Elevator", 45.0, 11.0, 6.0, 11.0 * 0.0254 / (2.0 * Math.PI), Map.of(
            Quantity.KV, 0.0, Quantity.CRUISE, 20.0, Quantity.ACCELERATION, 40.0,
            Quantity.SUPPLY_LIMIT, AUTO, Quantity.STATOR_LIMIT, AUTO));
        mechanism(b, "Arm", 60.0, 360.0, 4.0, 0.2, Map.of(
            Quantity.KV, 0.0, Quantity.CRUISE, 180.0, Quantity.ACCELERATION, 360.0,
            Quantity.SUPPLY_LIMIT, AUTO, Quantity.STATOR_LIMIT, AUTO));
        mechanism(b, "Wrist", 40.0, 360.0, 1.5, 0.1, Map.of(
            Quantity.KV, 0.0, Quantity.CRUISE, 300.0, Quantity.ACCELERATION, 600.0,
            Quantity.SUPPLY_LIMIT, 30.0, Quantity.STATOR_LIMIT, 40.0));
        mechanism(b, "EndEffector", 1.0, 1.0, AUTO, AUTO, Map.of(
            Quantity.SUPPLY_LIMIT, 30.0, Quantity.STATOR_LIMIT, 40.0));
        mechanism(b, "Turret", 20.0, 360.0, AUTO, AUTO, Map.of(
            Quantity.KV, 0.0, Quantity.SUPPLY_LIMIT, 30.0, Quantity.STATOR_LIMIT, 40.0));
        mechanism(b, "Shooter", 1.0, 1.0, AUTO, AUTO, Map.of(
            Quantity.KV, 0.12, Quantity.SUPPLY_LIMIT, AUTO, Quantity.STATOR_LIMIT, 80.0));
        mechanism(b, "IntakePivot", 30.0, 360.0, 3.0, 0.175, Map.of(
            Quantity.CRUISE, 360.0, Quantity.ACCELERATION, 720.0,
            Quantity.SUPPLY_LIMIT, 30.0, Quantity.STATOR_LIMIT, AUTO));
        mechanism(b, "IntakeRoller", 1.0, 1.0, AUTO, AUTO, Map.of(
            Quantity.SUPPLY_LIMIT, AUTO, Quantity.STATOR_LIMIT, AUTO, Quantity.STALL_CURRENT, AUTO));
        mechanism(b, "Indexer", 1.0, 1.0, AUTO, AUTO, Map.of(
            Quantity.SUPPLY_LIMIT, 30.0, Quantity.STATOR_LIMIT, 40.0));
        mechanism(b, "Climber", 100.0, 1.0, AUTO, AUTO, Map.of(
            Quantity.SUPPLY_LIMIT, 60.0, Quantity.STATOR_LIMIT, 80.0));
        return b.build();
    }

    static Resolved resolved() { return Resolved.of(selection()); }

    /** Every number of one mechanism; only the names of its fields come from the live selection. */
    private static void mechanism(HardwareSelection.Builder b, String name, double gearRatio,
            double outputPerRotation, double massKg, double radiusMeters, Map<Quantity, Double> values) {
        b.mechanism(name, m -> {
            Map<Quantity, TypedField> typed = new EnumMap<>(Quantity.class);
            m.typed().forEach((q, f) -> typed.put(q, new TypedField(f.key(), f.field(), values.get(q))));
            return new MechanismInputs(name, m.motorField(), Motor.KRAKEN_X60, name.equals("Elevator") ? 2 : 1,
                gearRatio, m.gearRatioField(), outputPerRotation, m.outputUnit(), typed, massKg, radiusMeters);
        });
    }
}
