package frc.robot.subsystems.leds;

import java.util.function.BooleanSupplier;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.LarsonAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

import frc.robot.Constants.LEDConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.hardware.LedBackend;
import frc.robot.hardware.Resolved;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;

/**
 * EXAMPLE MECHANISM (state-based): status LEDs on a CTRE CANdle.
 *
 * The LEDs are OUTPUT-ONLY: they read no hardware sensors, deriving their
 * pattern each loop from DriverStation data (which AdvantageKit already logs
 * automatically) plus BooleanSuppliers from other subsystems. So this subsystem
 * intentionally has no XxxIO layer - there is nothing to abstract for replay.
 * Call {@link #update()} once per loop.
 *
 * State priority (highest first): DISABLED (alliance Larson) > AUTONOMOUS
 * (rainbow) > HAS_GAME_PIECE (green) > VISION_TRACKING (strobing cyan) > ENDGAME
 * (strobing yellow) > TELEOP_IDLE (solid alliance).
 */
public class LEDs {

    public enum LEDState {
        DISABLED, AUTONOMOUS, HAS_GAME_PIECE, VISION_TRACKING, ENDGAME, TELEOP_IDLE
    }

    private static final RGBWColor kRed = new RGBWColor(255, 0, 0);
    private static final RGBWColor kBlue = new RGBWColor(0, 0, 255);
    private static final RGBWColor kGreen = new RGBWColor(0, 255, 0);
    private static final RGBWColor kCyan = new RGBWColor(0, 200, 255);
    private static final RGBWColor kYellow = new RGBWColor(255, 180, 0);
    private static final RGBWColor kPurple = new RGBWColor(120, 0, 255);

    private final CANdle candle; // null when Hardware.LEDS is NONE
    private final BooleanSupplier hasGamePiece;
    private final BooleanSupplier visionTracking;

    private static final int LED_COUNT = Resolved.Leds.count(); // onboard LEDs plus LEDConstants.STRIP_LENGTH

    private final SolidColor solidRequest = new SolidColor(0, LED_COUNT - 1);
    private final StrobeAnimation strobeRequest =
        new StrobeAnimation(0, LED_COUNT - 1).withSlot(0).withFrameRate(8);
    private final LarsonAnimation larsonRequest =
        new LarsonAnimation(0, LED_COUNT - 1).withSlot(0).withSize(6).withFrameRate(30);
    private final RainbowAnimation rainbowRequest =
        new RainbowAnimation(0, LED_COUNT - 1).withSlot(0).withFrameRate(40);
    private final EmptyAnimation clearAnimationRequest = new EmptyAnimation(0);

    private LEDState currentState = null;
    private RGBWColor displayedAllianceColor = null;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. Only two, because almost everything about these LEDs is a
    // decision rather than a number: which pattern means what is code, and
    // LED_COUNT is how many lights are physically soldered on (every animation is
    // built against it once, at construction, so a live value would not take
    // effect anyway and a wrong one addresses LEDs that do not exist).
    // ------------------------------------------------------------------
    private static final String GROUP = "Lights";

    private final LoggedTunableNumber brightness = new LoggedTunableNumber(
        TunableSpec.number("LEDs/Brightness", LEDConstants.BRIGHTNESS)
            .label("Lights: brightness")
            .group(GROUP)
            .unit("fraction of full brightness")
            .range(0.0, 1.0)
            .step(0.05)
            .constant("LEDConstants.BRIGHTNESS")
            .describe("How bright the whole strip runs. Turn it down in a dark venue where "
                    + "full brightness is blinding, or if the strip is drawing more current "
                    + "than you want on a match battery.")
            .build());
    private final LoggedTunableNumber endgameWarningTime = new LoggedTunableNumber(
        TunableSpec.number("LEDs/EndgameWarningTime", LEDConstants.ENDGAME_WARNING_TIME)
            .label("Lights: endgame warning starts with")
            .group(GROUP)
            .unit("seconds left in the match")
            .range(0.0, 60.0)
            .step(1.0)
            .constant("LEDConstants.ENDGAME_WARNING_TIME")
            .describe("How much time is left when the strip starts flashing to tell the drive "
                    + "team to go and climb. Set it to however long your climb actually takes, "
                    + "plus the time to drive there.")
            .build());

    public LEDs(BooleanSupplier hasGamePiece, BooleanSupplier visionTracking) {
        this(Resolved.shipped().selection().leds(), hasGamePiece, visionTracking);
    }

    LEDs(LedBackend backend, BooleanSupplier hasGamePiece, BooleanSupplier visionTracking) {
        this.hasGamePiece = hasGamePiece;
        this.visionTracking = visionTracking;

        if (backend == LedBackend.NONE) {
            candle = null;
            return;
        }
        candle = new CANdle(LEDConstants.CANDLE_ID, SwerveConstants.CAN_BUS_HANDLE);
        CANdleConfiguration config = new CANdleConfiguration();
        // GRB is common for WS2812/Neopixel strips. VERIFY: change if colors look swapped.
        config.LED.StripType = StripTypeValue.GRB;
        config.LED.BrightnessScalar = LEDConstants.BRIGHTNESS;
        candle.getConfigurator().apply(config);
    }

    private LEDState computeState() {
        if (DriverStation.isDisabled()) return LEDState.DISABLED;
        if (DriverStation.isAutonomousEnabled()) return LEDState.AUTONOMOUS;
        if (hasGamePiece.getAsBoolean()) return LEDState.HAS_GAME_PIECE;
        if (visionTracking.getAsBoolean()) return LEDState.VISION_TRACKING;
        double matchTime = DriverStation.getMatchTime();
        if (DriverStation.isTeleopEnabled() && matchTime > 0 && matchTime <= endgameWarningTime.get()) {
            return LEDState.ENDGAME;
        }
        return LEDState.TELEOP_IDLE;
    }

    private RGBWColor allianceColor() {
        return DriverStation.getAlliance().map(a -> a == Alliance.Red ? kRed : kBlue).orElse(kPurple);
    }

    private void applyState(LEDState state) {
        if (candle == null) {
            return;
        }
        switch (state) {
            case DISABLED: candle.setControl(larsonRequest.withColor(allianceColor())); break;
            case AUTONOMOUS: candle.setControl(rainbowRequest); break;
            case HAS_GAME_PIECE:
                candle.setControl(clearAnimationRequest);
                candle.setControl(solidRequest.withColor(kGreen));
                break;
            case VISION_TRACKING: candle.setControl(strobeRequest.withColor(kCyan)); break;
            case ENDGAME: candle.setControl(strobeRequest.withColor(kYellow)); break;
            case TELEOP_IDLE:
            default:
                candle.setControl(clearAnimationRequest);
                candle.setControl(solidRequest.withColor(allianceColor()));
                break;
        }
    }

    public LEDState getState() { return currentState; }

    /** Recomputes and applies the LED state. Call once per loop. */
    public void update() {
        if (brightness.hasChanged() && candle != null) {
            // Brightness is a device config, not a pattern, so it is pushed to
            // the CANdle rather than read per loop. Re-applying it does not change
            // which pattern is showing.
            //
            // This applies a WHOLE config object, so every field it does not set
            // goes back to the firmware default. That is why StripType is set
            // here as well as in the constructor: if you add a third CANdle
            // setting up there, add it here too or a brightness edit will quietly
            // undo it.
            CANdleConfiguration config = new CANdleConfiguration();
            config.LED.StripType = StripTypeValue.GRB;
            config.LED.BrightnessScalar = brightness.get();
            candle.getConfigurator().apply(config);
        }
        LEDState desired = computeState();
        RGBWColor alliance = allianceColor();
        boolean allianceChanged =
            (desired == LEDState.DISABLED || desired == LEDState.TELEOP_IDLE) && alliance != displayedAllianceColor;
        if (desired != currentState || allianceChanged) {
            applyState(desired);
            currentState = desired;
            displayedAllianceColor = alliance;
        }
    }
}
