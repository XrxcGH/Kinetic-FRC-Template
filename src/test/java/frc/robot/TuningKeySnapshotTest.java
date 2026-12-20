package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

import org.junit.jupiter.api.Test;

/**
 * Pins every live tunable key (frc-tuning/1.1) to the list the template had
 * before the hardware backends work started (main at f09fba3, the WPILib 2026
 * template, whose key set equals wpilib-2027 at 91f3e10). Swapping
 * a motor or a backend may move an entry's default and its range, because both
 * follow the hardware; it must never add, remove, or rename a key, because a
 * client stores its edits and its snapshot paste targets by key.
 *
 * <p>The keys are read from the source, the same way a person would find them:
 * every {@code TunableSpec.number/bool/legacyBoolean("key", ...)} and
 * {@code new LoggedTunableNumber("key", ...)}, plus every literal key passed to a
 * subsystem's own preset helper (a {@code private static LoggedTunableNumber}
 * method whose first parameter is {@code String key}).
 *
 * <p>Adding a key on purpose is a protocol change: update the list here in the
 * same commit and say so in the commit message.
 */
class TuningKeySnapshotTest {

    /** The keys at main f09fba3, sorted. */
    private static final List<String> SNAPSHOT = List.of(
        "Arm/AllowedError", "Arm/AtTargetMaxVelocity", "Arm/IntakeAngle", "Arm/ManualSpeedLimit",
        "Arm/MaxAcceleration", "Arm/MaxAngle", "Arm/MaxVelocity", "Arm/MinAngle", "Arm/ProfileTolerance",
        "Arm/ScoreAngle", "Arm/StatorCurrentLimit", "Arm/StowedAngle", "Arm/SupplyCurrentLimit", "Arm/kD",
        "Arm/kG", "Arm/kI", "Arm/kP", "Arm/kS", "Arm/kV",
        "Climber/AllowedError", "Climber/AtTargetMaxVelocity", "Climber/ClimbedPosition",
        "Climber/ExtendedPosition", "Climber/ManualSpeedLimit", "Climber/MaxPosition", "Climber/MinPosition",
        "Climber/RetractedPosition", "Climber/StatorCurrentLimit", "Climber/SupplyCurrentLimit",
        "Climber/kD", "Climber/kI", "Climber/kP",
        "Elevator/AllowedError", "Elevator/AtTargetMaxVelocity", "Elevator/HighHeight", "Elevator/LowHeight",
        "Elevator/ManualSpeedLimit", "Elevator/MaxAcceleration", "Elevator/MaxPosition",
        "Elevator/MaxVelocity", "Elevator/MidHeight", "Elevator/MinPosition", "Elevator/ProfileTolerance",
        "Elevator/StatorCurrentLimit", "Elevator/StowedHeight", "Elevator/SupplyCurrentLimit",
        "Elevator/SyncTolerance", "Elevator/kD", "Elevator/kG", "Elevator/kI", "Elevator/kP", "Elevator/kS",
        "Elevator/kV",
        "EndEffector/HoldSpeed", "EndEffector/IntakeSpeed", "EndEffector/ScoreSpeed",
        "EndEffector/StatorCurrentLimit", "EndEffector/SupplyCurrentLimit",
        "Indexer/EjectSpeed", "Indexer/FeedSpeed", "Indexer/IntakeSpeed", "Indexer/StatorCurrentLimit",
        "Indexer/SupplyCurrentLimit",
        "Intake/DeployedAngle", "Intake/PivotAllowedError", "Intake/PivotAtTargetMaxVelocity",
        "Intake/PivotKD", "Intake/PivotKG", "Intake/PivotKI", "Intake/PivotKP",
        "Intake/PivotMaxAcceleration", "Intake/PivotMaxAngle", "Intake/PivotMaxVelocity",
        "Intake/PivotMinAngle", "Intake/PivotProfileTolerance", "Intake/PivotStatorCurrentLimit",
        "Intake/PivotSupplyCurrentLimit", "Intake/RetractedAngle", "Intake/RollerStatorCurrentLimit",
        "Intake/RollerSupplyCurrentLimit", "Intake/StallCurrent", "Intake/StallDebounce",
        "Intake/StallVelocity", "Intake/UnjamDuration", "Intake/UnjamSpeed",
        "LEDs/Brightness", "LEDs/EndgameWarningTime",
        "Shooter/AtSpeedDebounce", "Shooter/AtSpeedOverspeedAllowance", "Shooter/AtSpeedTolerance",
        "Shooter/IdleRps", "Shooter/StatorCurrentLimit", "Shooter/SupplyCurrentLimit", "Shooter/TrimRps",
        "Shooter/kD", "Shooter/kI", "Shooter/kP", "Shooter/kS", "Shooter/kV",
        "Swerve/DriveCurrentLimit", "Swerve/DriveKa", "Swerve/DriveKp", "Swerve/DriveKs", "Swerve/DriveKv",
        "Swerve/SteerCurrentLimit", "Swerve/SteerKd", "Swerve/SteerKp",
        "Turret/AllowedError", "Turret/AtTargetMaxVelocity", "Turret/ManualSpeedLimit", "Turret/MaxAngle",
        "Turret/MinAngle", "Turret/StatorCurrentLimit", "Turret/SupplyCurrentLimit", "Turret/kD",
        "Turret/kI", "Turret/kP", "Turret/kS", "Turret/kV",
        "Vision/MaxAmbiguity", "Vision/MaxAngularSpeed", "Vision/MaxObservationAge",
        "Vision/MaxPoseJumpMulti", "Vision/MaxPoseJumpSingle", "Vision/MaxTagDistance",
        "Vision/MultiTagHeadingTrust", "Vision/MultiTagPositionTrust", "Vision/PoseJumpBypassSec",
        "Vision/RecentFixSeconds", "Vision/SingleTagHeadingTrust", "Vision/SingleTagPositionTrust",
        "Wrist/AllowedError", "Wrist/AtTargetMaxVelocity", "Wrist/IntakeAngle", "Wrist/ManualSpeedLimit",
        "Wrist/MaxAcceleration", "Wrist/MaxAngle", "Wrist/MaxVelocity", "Wrist/MinAngle",
        "Wrist/ProfileTolerance", "Wrist/ScoreAngle", "Wrist/StatorCurrentLimit", "Wrist/StowedAngle",
        "Wrist/SupplyCurrentLimit", "Wrist/kD", "Wrist/kG", "Wrist/kI", "Wrist/kP", "Wrist/kS", "Wrist/kV");

    private static final Pattern SPEC = Pattern.compile(
        "TunableSpec\\.(?:number|bool|legacyBoolean)\\(\\s*\"([^\"]+)\"");
    private static final Pattern DIRECT = Pattern.compile(
        "new LoggedTunable(?:Number|Boolean)\\(\\s*\"([^\"]+)\"");
    private static final Pattern HELPER = Pattern.compile(
        "private static LoggedTunable\\w+\\s+(\\w+)\\(\\s*String key\\b");

    /** Every key declared in {@code src/main/java}. */
    static Set<String> declaredKeys() throws Exception {
        Set<String> keys = new TreeSet<>();
        try (Stream<Path> files = Files.walk(Path.of("src", "main", "java"))) {
            for (Path f : (Iterable<Path>) files::iterator) {
                if (f.toString().endsWith(".java")) {
                    keys.addAll(keysIn(Files.readString(f)));
                }
            }
        }
        return keys;
    }

    static Set<String> keysIn(String source) {
        Set<String> keys = new TreeSet<>();
        for (Pattern p : new Pattern[] {SPEC, DIRECT}) {
            Matcher m = p.matcher(source);
            while (m.find()) {
                keys.add(m.group(1));
            }
        }
        Matcher h = HELPER.matcher(source);
        while (h.find()) {
            Matcher call = Pattern.compile("\\b" + h.group(1) + "\\(\\s*\"([^\"]+)\"").matcher(source);
            while (call.find()) {
                keys.add(call.group(1));
            }
        }
        return keys;
    }

    @Test
    void theScannerFindsDirectAndHelperKeys() {
        String src = "TunableSpec.number(\"A/x\", 1.0)\n"
            + "TunableSpec.number(\n    \"A/y\", 2.0)\n"
            + "new LoggedTunableNumber(\"A/z\", 3.0)\n"
            + "private final LoggedTunableNumber p = preset(\n        \"A/Preset\", 4.0);\n"
            + "private static LoggedTunableNumber preset(\n            String key, double v) {\n"
            + "    return new LoggedTunableNumber(TunableSpec.number(key, v).build());\n}\n";
        assertEquals(Set.of("A/x", "A/y", "A/z", "A/Preset"), keysIn(src));
    }

    @Test
    void noTunableKeyWasAddedRemovedOrRenamed() throws Exception {
        Set<String> now = declaredKeys();
        List<String> added = new ArrayList<>();
        List<String> removed = new ArrayList<>();
        for (String k : now) {
            if (!SNAPSHOT.contains(k)) {
                added.add(k);
            }
        }
        for (String k : SNAPSHOT) {
            if (!now.contains(k)) {
                removed.add(k);
            }
        }
        assertTrue(added.isEmpty() && removed.isEmpty(),
            "frc-tuning/1.1 keys changed. Added: " + added + ". Removed: " + removed
                + ". A hardware swap may move a default or a range, never a key.");
        assertEquals(150, SNAPSHOT.size());
    }
}
