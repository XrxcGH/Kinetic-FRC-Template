package frc.robot.hardware;

import java.util.EnumSet;
import java.util.Set;

/**
 * Swerve drive ratios, as motor turns per wheel turn. Which modules offer a
 * ratio is listed by {@link SwerveModule#ratios()}, the one place that pairing
 * is written.
 *
 * <p>SDS MK4i and MK4n ratios are written as their tooth-count products
 * (pinion stage x middle stage x bevel stage), so a typo in one number cannot
 * pass the catalog test. The "+" ratios swap the 14-tooth pinion for a
 * 16-tooth one. REV MAXSwerve ratios are REV's {@code 45 * 22 / (pinion * 15)}.
 * The MK5 ratios are SDS's published values, written as exact fractions.
 *
 * <p>The WCP set-and-pinion ratios are not here yet: their overall ratios were
 * read from WCP's printed tables and the tooth-count check is still owed, so
 * WCP and Thrifty modules run as {@link #CUSTOM} until it is done.
 */
public enum ModuleRatio {
    L1((50.0 / 14.0) * (19.0 / 25.0) * (45.0 / 15.0)),
    L2((50.0 / 14.0) * (17.0 / 27.0) * (45.0 / 15.0)),
    L3((50.0 / 14.0) * (16.0 / 28.0) * (45.0 / 15.0)),
    L1_PLUS((50.0 / 16.0) * (19.0 / 25.0) * (45.0 / 15.0)),
    L2_PLUS((50.0 / 16.0) * (17.0 / 27.0) * (45.0 / 15.0)),
    L3_PLUS((50.0 / 16.0) * (16.0 / 28.0) * (45.0 / 15.0)),
    R1(225.0 / 32.0),
    R2(675.0 / 112.0),
    R3(675.0 / 128.0),
    MAXSWERVE_12T(45.0 * 22.0 / (12.0 * 15.0)),
    MAXSWERVE_13T(45.0 * 22.0 / (13.0 * 15.0)),
    MAXSWERVE_14T(45.0 * 22.0 / (14.0 * 15.0)),
    /** Not a catalog ratio: {@code SwerveConstants.DRIVE_GEAR_RATIO} must be typed. */
    CUSTOM(Double.NaN);

    private final double reduction;

    ModuleRatio(double reduction) {
        this.reduction = reduction;
    }

    /** Motor turns per wheel turn; NaN for {@link #CUSTOM}. */
    public double reduction() { return reduction; }

    /** The modules that offer this ratio. {@link #CUSTOM} fits every module. */
    public Set<SwerveModule> modules() {
        Set<SwerveModule> out = EnumSet.noneOf(SwerveModule.class);
        for (SwerveModule module : SwerveModule.values()) {
            if (module.ratios().contains(this)) {
                out.add(module);
            }
        }
        return out;
    }
}
