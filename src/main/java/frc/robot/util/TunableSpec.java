package frc.robot.util;

/**
 * The metadata for ONE tunable value: what to call it, what unit it is in, how
 * far it may be moved, and whether moving it while the robot is enabled is safe.
 *
 * <h2>Why this exists</h2>
 * A tunable published as a bare NetworkTables number is a number and nothing
 * else. A dashboard cannot draw a slider for it, because it does not know the
 * range. It cannot label it, because "Shooter/kP" is a Java field name, not
 * English. And it cannot protect anybody, because it does not know that a stator
 * current limit and a P gain are different kinds of thing: one of them must not
 * be touched while a mechanism is moving and the other is the whole point of
 * live tuning. Somebody who does not write Java cannot be handed a raw
 * NetworkTables key and be expected to do anything useful, let alone safe, with
 * it. This class is the difference between a key and a control.
 *
 * <h2>Where the numbers are enforced</h2>
 * {@link #minimum()} and {@link #maximum()} are published so a client can DRAW a
 * bounded control, but they are not enforced there. They are enforced in
 * {@link LoggedTunableNumber#get()}, on the robot, on every read. See the comment
 * on that method. A bound that only exists in a user interface is not a bound.
 *
 * <h2>Declaring one</h2>
 * <pre>
 *   private final LoggedTunableNumber kP = new LoggedTunableNumber(
 *       TunableSpec.number("Shooter/kP", ShooterConstants.kP)
 *           .label("Shooter P gain")
 *           .unit("volts per rotation/sec of error")
 *           .range(0.0, 1.0)
 *           .step(0.005)
 *           .constant("ShooterConstants.kP")
 *           .describe("How hard the shooter corrects a speed error. Higher catches "
 *                   + "up faster; too high makes the wheel buzz.")
 *           .build());
 * </pre>
 *
 * A spec built this way is {@link #declared()}. The two-argument
 * {@code LoggedTunableNumber(key, default)} constructor still works and produces
 * an UNDECLARED spec instead; see {@link #legacy(String, double)} for exactly
 * what that gets you and why it is not as good.
 */
public final class TunableSpec {

    /** What kind of control a client should draw for this entry. */
    public enum Type {
        /** A double. Bounded by {@link TunableSpec#minimum()}/{@link TunableSpec#maximum()}. */
        NUMBER,
        /** A true/false toggle. Its own type is its bound, so min/max are 0 and 1. */
        BOOLEAN
    }

    /**
     * The bound given to a tunable declared through the old two-argument
     * constructors, which carry no metadata of their own.
     *
     * <p>This is a BACKSTOP, not a bound. The robot has no idea what an undeclared
     * value means, so it cannot pick a meaningful range for it; what it can do is
     * refuse to hand a mechanism a number that could only have come from a bug -
     * a stuck slider, a units mix-up, a client that wrote 1e9, a NaN. Plus or
     * minus a thousand is far too wide to protect a gain and still narrow enough
     * that nothing insane gets through. Declare a real spec and you get a real
     * bound; that is the entire trade, and it is why the default is deliberately
     * unimpressive rather than clever. A derived default (say, ten times the
     * shipped value) would look tighter while being an outright guess, and a
     * guess that silently caps a value a team legitimately needs is worse than a
     * backstop that says what it is.
     */
    public static final double LEGACY_BOUND = 1000.0;

    private final String key;
    private final String label;
    private final String group;
    private final String unit;
    private final Type type;
    private final double minimum;
    private final double maximum;
    private final double step;
    private final double defaultValue;
    private final boolean safeWhileEnabled;
    private final String description;
    private final String constant;
    private final boolean declared;

    private TunableSpec(Builder b) {
        // Validate at CONSTRUCTION, which for every tunable in this project means
        // during subsystem field initialization, which means `./gradlew test` and
        // `simulateJava` both trip over a malformed spec on a laptop. The
        // alternative (quietly repairing it) hides the mistake until the one
        // moment it matters, which is somebody dragging the control at an event.
        require(b.key != null && !b.key.isBlank(), "a tunable needs a key");
        require(!b.key.startsWith("/"),
            "tunable key '" + b.key + "' must be relative to " + TuningManifest.ROOT
                + " (no leading slash)");
        require(!b.key.startsWith(TuningManifest.RESERVED_PREFIX),
            "tunable key '" + b.key + "' starts with '" + TuningManifest.RESERVED_PREFIX
                + "', which is reserved for the protocol's own keys");
        require(b.key.indexOf(' ') < 0, "tunable key '" + b.key + "' must not contain spaces");
        require(b.minimum <= b.maximum,
            "tunable '" + b.key + "' has minimum " + b.minimum + " above maximum " + b.maximum);
        require(Double.isFinite(b.minimum) && Double.isFinite(b.maximum),
            "tunable '" + b.key + "' needs FINITE bounds; an infinite bound is not a bound");
        require(b.defaultValue >= b.minimum && b.defaultValue <= b.maximum,
            "tunable '" + b.key + "' ships default " + b.defaultValue
                + ", which is outside its own declared range [" + b.minimum + ", " + b.maximum + "]");
        require(b.step >= 0.0 && Double.isFinite(b.step),
            "tunable '" + b.key + "' has a negative or non-finite step");
        if (b.declared) {
            // Only enforced on DECLARED specs: the whole point of declaring one is
            // that a person who does not know what the constant does can read the
            // control and understand it. A spec with no description is a raw NT key
            // wearing a hat.
            require(b.description != null && !b.description.isBlank(),
                "tunable '" + b.key + "' is declared but has no description; write one line "
                    + "explaining it to somebody who does not know what the constant does");
            // And a declared NUMBER must say what its range is, rather than
            // inheriting the backstop. `declared: true` is a promise to a client
            // that the bounds were considered and are safe to draw a slider
            // across, and a forgotten range() would keep making that promise while
            // handing somebody a control that sweeps plus or minus a thousand. The
            // backstop exists to catch a value nobody described; it is not a range
            // anybody chose, and the two must not be able to look alike. A BOOLEAN
            // is exempt because its type is its own bound.
            require(b.type != Type.NUMBER || b.rangeSet,
                "tunable '" + b.key + "' is declared but never called range(min, max); a "
                    + "declared entry tells a client its bounds are real, so say what they are");
        }

        this.key = b.key;
        this.type = b.type;
        this.unit = b.unit == null ? "" : b.unit;
        this.minimum = b.minimum;
        this.maximum = b.maximum;
        this.step = b.step;
        this.defaultValue = b.defaultValue;
        this.safeWhileEnabled = b.safeWhileEnabled;
        this.description = b.description == null ? "" : b.description;
        this.constant = b.constant == null ? "" : b.constant;
        this.declared = b.declared;
        this.label = (b.label == null || b.label.isBlank()) ? defaultLabel(b.key) : b.label;
        this.group = (b.group == null || b.group.isBlank()) ? defaultGroup(b.key) : b.group;
    }

    // ------------------------------------------------------------------
    // Factories
    // ------------------------------------------------------------------

    /** Starts a DECLARED number spec. Set at least a range and a description. */
    public static Builder number(String key, double defaultValue) {
        Builder b = new Builder(key, Type.NUMBER);
        b.defaultValue = defaultValue;
        b.declared = true;
        // Seeded wide so a default is never momentarily out of range while the
        // builder is being filled in. It is not a fallback: build() refuses a
        // DECLARED number that never called range(), and refuses a default that
        // falls outside whatever range is finally set.
        b.minimum = -LEGACY_BOUND;
        b.maximum = LEGACY_BOUND;
        return b;
    }

    /** Starts a DECLARED boolean spec. A boolean's type is its own bound. */
    public static Builder bool(String key, boolean defaultValue) {
        Builder b = new Builder(key, Type.BOOLEAN);
        b.defaultValue = defaultValue ? 1.0 : 0.0;
        b.declared = true;
        b.minimum = 0.0;
        b.maximum = 1.0;
        b.step = 1.0;
        return b;
    }

    /**
     * The spec given to {@code new LoggedTunableNumber(key, default)}, the
     * constructor that predates this class and that no subsystem in the
     * template uses any more.
     *
     * <p>It is a real spec, so the robot still clamps and the entry still appears
     * in the manifest, but it is marked {@link #declared()} false and a client is
     * expected to render it as a plain, unlabeled number box with a warning
     * rather than pretending the bounds mean anything. It is also assumed SAFE
     * while enabled, because every existing use of these constructors is a
     * closed-loop gain (a gain is exactly the thing you want to change while the
     * mechanism is moving, and that is the point of live tuning). If you add a
     * tunable that is NOT safe while enabled, you must declare a spec: the robot
     * cannot infer it, and guessing wrong here is the failure this whole protocol
     * exists to prevent.
     */
    public static TunableSpec legacy(String key, double defaultValue) {
        Builder b = new Builder(key, Type.NUMBER);
        b.defaultValue = defaultValue;
        b.declared = false;
        b.minimum = Math.min(-LEGACY_BOUND, defaultValue);
        b.maximum = Math.max(LEGACY_BOUND, defaultValue);
        b.description = "Undeclared tunable. Nobody has written down what this does, "
            + "what unit it is in, or what a safe range for it is.";
        return b.build();
    }

    /** The boolean twin of {@link #legacy(String, double)}. */
    public static TunableSpec legacyBoolean(String key, boolean defaultValue) {
        Builder b = new Builder(key, Type.BOOLEAN);
        b.defaultValue = defaultValue ? 1.0 : 0.0;
        b.declared = false;
        b.minimum = 0.0;
        b.maximum = 1.0;
        b.step = 1.0;
        b.description = "Undeclared toggle. Nobody has written down what this does.";
        return b.build();
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /** NT key relative to {@link TuningManifest#ROOT}, e.g. {@code "Shooter/kP"}. */
    public String key() { return key; }

    /** What a person should see next to the control, e.g. "Shooter P gain". */
    public String label() { return label; }

    /** The tab or folder this belongs in. Defaults to the key's first segment. */
    public String group() { return group; }

    /** Unit as plain words ("amps", "degrees", "volts per rotation/sec"); may be empty. */
    public String unit() { return unit; }

    /** NUMBER or BOOLEAN. */
    public Type type() { return type; }

    /** Lowest value the ROBOT will act on. Enforced in {@link LoggedTunableNumber#get()}. */
    public double minimum() { return minimum; }

    /** Highest value the ROBOT will act on. Enforced in {@link LoggedTunableNumber#get()}. */
    public double maximum() { return maximum; }

    /** Suggested increment for a client's stepper or slider. 0 means "client decides". */
    public double step() { return step; }

    /** The value compiled into the deployed code. Every reboot returns here. */
    public double defaultValue() { return defaultValue; }

    /** The deployed default as a boolean (BOOLEAN specs only). */
    public boolean defaultAsBoolean() { return defaultValue != 0.0; }

    /**
     * False for anything whose change is unsafe on a moving robot: a current
     * limit, a soft limit, a gear ratio, a mechanism zero. The robot FREEZES such
     * a value while enabled and applies the pending edit at the next disable.
     */
    public boolean safeWhileEnabled() { return safeWhileEnabled; }

    /** One line, in English, for somebody who does not know what the constant does. */
    public String description() { return description; }

    /**
     * Where to paste the number to make it permanent, e.g.
     * {@code "ShooterConstants.kP"}. Empty when nobody wrote it down. Nothing
     * reads this file path automatically; it is the human's map from a live value
     * back to the line of Java that survives a reboot.
     */
    public String constant() { return constant; }

    /** True when a human wrote this spec; false for the metadata-free constructors. */
    public boolean declared() { return declared; }

    // ------------------------------------------------------------------
    // JSON (hand-rolled: adding a JSON dependency to a template that must build
    // offline on a school laptop is not worth eighty lines of string building)
    // ------------------------------------------------------------------

    /** Appends this entry as a JSON object. See TUNING-PROTOCOL.md for the schema. */
    void appendJson(StringBuilder out) {
        out.append('{');
        jsonString(out, "key", key).append(',');
        jsonString(out, "path", TuningManifest.ROOT + "/" + key).append(',');
        jsonString(out, "applied", TuningManifest.appliedPath(key)).append(',');
        jsonString(out, "label", label).append(',');
        jsonString(out, "group", group).append(',');
        jsonString(out, "type", type == Type.NUMBER ? "number" : "boolean").append(',');
        jsonString(out, "unit", unit).append(',');
        jsonNumber(out, "min", minimum).append(',');
        jsonNumber(out, "max", maximum).append(',');
        jsonNumber(out, "step", step).append(',');
        if (type == Type.BOOLEAN) {
            out.append("\"default\":").append(defaultAsBoolean()).append(',');
        } else {
            jsonNumber(out, "default", defaultValue).append(',');
        }
        out.append("\"safeWhileEnabled\":").append(safeWhileEnabled).append(',');
        out.append("\"declared\":").append(declared).append(',');
        jsonString(out, "constant", constant).append(',');
        jsonString(out, "description", description);
        out.append('}');
    }

    private static StringBuilder jsonString(StringBuilder out, String name, String value) {
        out.append('"').append(name).append("\":");
        return escape(out, value);
    }

    private static StringBuilder jsonNumber(StringBuilder out, String name, double value) {
        // Every bound is validated finite above, so no NaN/Infinity can reach here
        // and produce a document no JSON parser will accept.
        return out.append('"').append(name).append("\":").append(value);
    }

    private static StringBuilder escape(StringBuilder out, String value) {
        out.append('"');
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            switch (c) {
                case '"': out.append("\\\""); break;
                case '\\': out.append("\\\\"); break;
                case '\n': out.append("\\n"); break;
                case '\r': out.append("\\r"); break;
                case '\t': out.append("\\t"); break;
                default:
                    if (c < 0x20) {
                        out.append(String.format("\\u%04x", (int) c));
                    } else {
                        out.append(c);
                    }
            }
        }
        return out.append('"');
    }

    // ------------------------------------------------------------------

    private static String defaultLabel(String key) {
        int slash = key.lastIndexOf('/');
        return slash < 0 ? key : key.substring(slash + 1);
    }

    private static String defaultGroup(String key) {
        int slash = key.indexOf('/');
        return slash <= 0 ? "General" : key.substring(0, slash);
    }

    private static void require(boolean condition, String message) {
        if (!condition) {
            throw new IllegalArgumentException("[Tuning] " + message);
        }
    }

    /** Fluent builder. Every setter is optional except the ones build() insists on. */
    public static final class Builder {
        private final String key;
        private final Type type;
        private String label;
        private String group;
        private String unit = "";
        private double minimum;
        private double maximum;
        /** True once range() has actually been called. See the declared check above. */
        private boolean rangeSet;
        private double step = 0.0;
        private double defaultValue;
        private boolean safeWhileEnabled = true;
        private String description;
        private String constant;
        private boolean declared;

        private Builder(String key, Type type) {
            this.key = key;
            this.type = type;
        }

        /** Human name shown next to the control. Defaults to the key's last segment. */
        public Builder label(String label) { this.label = label; return this; }

        /** Tab/folder name. Defaults to the key's first segment ("Shooter/kP" -> "Shooter"). */
        public Builder group(String group) { this.group = group; return this; }

        /** Unit in plain words, e.g. "amps", "degrees", "volts per rotation/sec". */
        public Builder unit(String unit) { this.unit = unit; return this; }

        /** The range the ROBOT will honor. Both ends must be finite. */
        public Builder range(double minimum, double maximum) {
            this.minimum = minimum;
            this.maximum = maximum;
            this.rangeSet = true;
            return this;
        }

        /** Suggested client increment. Leave unset to let the client choose. */
        public Builder step(double step) { this.step = step; return this; }

        /**
         * Marks this value as one that must NOT change on a moving robot: a
         * current limit, a soft limit, a gear ratio, a mechanism zero, or a preset
         * position. The robot then freezes it while enabled and applies the pending
         * edit at the next disable. Gains and the speeds of wheels and rollers are
         * not in this category; freezing a gain would defeat the point of tuning one.
         */
        public Builder unsafeWhileEnabled() { this.safeWhileEnabled = false; return this; }

        /** Where the permanent copy lives, e.g. "ShooterConstants.kP". */
        public Builder constant(String constant) { this.constant = constant; return this; }

        /** One line for somebody who does not know what the constant does. Required. */
        public Builder describe(String description) { this.description = description; return this; }

        public TunableSpec build() { return new TunableSpec(this); }
    }
}
