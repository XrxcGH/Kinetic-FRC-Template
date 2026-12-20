package frc.robot.hardware;

import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;

/**
 * The power-distribution backends, for per-channel current. All three use
 * WPILib's {@code PowerDistribution}, so none needs a vendordep.
 */
public enum PowerBackend {
    /** No power-distribution IO (the default): nothing changes until a team opts in. */
    NONE(null),
    REV_PDH(ModuleType.kRev),
    CTRE_PDP(ModuleType.kCTRE);

    private final ModuleType moduleType;

    PowerBackend(ModuleType moduleType) {
        this.moduleType = moduleType;
    }

    /** WPILib's module type for this backend, or null for {@link #NONE}. */
    public ModuleType moduleType() { return moduleType; }
}
