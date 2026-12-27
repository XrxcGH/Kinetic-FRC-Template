package frc.robot.auto;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * ONE named robot action that a composed routine may use as a step, plus the
 * numeric parameters it takes and the bounds the ROBOT will hold them to.
 *
 * <h2>Why an action is not just a NamedCommand</h2>
 * PathPlanner's {@code NamedCommands} is a name to {@link Command} map with no
 * way to list what is in it, no description, and no parameters. That is enough
 * for a {@code .auto} file, which was authored on a laptop by somebody who knew
 * the names, and not enough for a person composing a routine at an event from a
 * dashboard. They need to be offered the steps that exist rather than guessing a
 * name that silently does nothing, they need one line of English saying what each
 * one does, and a step like "wait" is useless without a number attached to it.
 * So this class carries the same thing a {@link frc.robot.util.TunableSpec}
 * carries for a tunable: identity, a description a non-programmer can read, and a
 * range.
 *
 * <h2>The bounds are enforced here, on the robot</h2>
 * {@link #build(double[])} clamps every parameter before the factory ever sees
 * it, for the same reason {@code LoggedTunableNumber.get()} clamps: the routine
 * text arrives over NetworkTables, which is unauthenticated and writable by
 * anything that can reach the robot, and a bound that exists only in a client is
 * not a bound. A routine asking to wait 900 seconds gets the declared maximum,
 * not 900 seconds.
 *
 * <h2>Declaring one</h2>
 * <pre>
 *   composer.register(AutoAction.named("Wait", "Sit still before the next step.")
 *       .param("seconds", "seconds", 0.0, AutoConstants.AUTO_SECONDS, 1.0,
 *              "How long to wait. The longest wait is the whole autonomous.")
 *       .build(params -&gt; Commands.waitSeconds(params[0])));
 * </pre>
 *
 * <p>The factory MUST return a fresh {@link Command} every call. WPILib forbids
 * scheduling or re-composing one Command instance twice, and a composed routine
 * is rebuilt from scratch on every autonomous enable.
 */
public final class AutoAction {

    /**
     * One numeric parameter of an action.
     *
     * <p>Validated at construction, which for every action in this project means
     * during {@code RobotContainer}'s constructor, which means {@code ./gradlew
     * test} and {@code simulateJava} both trip over a malformed action definition
     * on a laptop instead of at an event.
     */
    public record Param(String name, String unit, double minimum, double maximum,
            double defaultValue, String description) {

        public Param {
            require(name != null && !name.isBlank(), "an action parameter needs a name");
            require(description != null && !description.isBlank(),
                "action parameter '" + name + "' has no description; write one line explaining "
                    + "it to somebody who does not know what the number does");
            require(Double.isFinite(minimum) && Double.isFinite(maximum),
                "action parameter '" + name + "' needs FINITE bounds; an infinite bound is not "
                    + "a bound");
            require(minimum <= maximum,
                "action parameter '" + name + "' has minimum " + minimum + " above maximum "
                    + maximum);
            require(defaultValue >= minimum && defaultValue <= maximum,
                "action parameter '" + name + "' defaults to " + defaultValue
                    + ", which is outside its own range [" + minimum + ", " + maximum + "]");
            unit = unit == null ? "" : unit;
        }

        /**
         * The value the robot will actually use for a requested one.
         *
         * <p>A non-finite request becomes the declared default rather than being
         * clamped, because NaN survives a clamp (every comparison against NaN is
         * false) and then propagates silently into whatever the action drives.
         * Same rule, same reason, as the tuning protocol's rule 4.
         */
        public double resolve(double requested) {
            return Double.isFinite(requested)
                ? MathUtil.clamp(requested, minimum, maximum) : defaultValue;
        }

        /** True when the request had to be changed, which the validation report says out loud. */
        public boolean wouldChange(double requested) {
            return resolve(requested) != requested;
        }

        void appendJson(StringBuilder out) {
            out.append('{');
            AutoCatalog.jsonString(out, "name", name).append(',');
            AutoCatalog.jsonString(out, "unit", unit).append(',');
            out.append("\"min\":").append(minimum).append(',');
            out.append("\"max\":").append(maximum).append(',');
            out.append("\"default\":").append(defaultValue).append(',');
            AutoCatalog.jsonString(out, "description", description);
            out.append('}');
        }
    }

    private final String name;
    private final String description;
    private final List<Param> params;
    private final Function<double[], Command> factory;

    private AutoAction(Builder builder) {
        // The grammar in AutoRoutine splits a step line on these characters, so an
        // action named with one of them could be written down but never parsed
        // back. Refusing it here, at declaration, is the only place the mistake is
        // cheap: the alternative is a step that a client offers, a person picks,
        // and the robot then reports as unknown.
        require(builder.name != null && !builder.name.isBlank(), "an action needs a name");
        require(builder.name.equals(builder.name.trim()),
            "action name '" + builder.name + "' has leading or trailing spaces");
        for (char c : AutoRoutine.RESERVED_CHARACTERS.toCharArray()) {
            require(builder.name.indexOf(c) < 0,
                "action name '" + builder.name + "' contains '" + c + "', which the routine "
                    + "grammar uses as punctuation. See AutoRoutine.");
        }
        require(builder.description != null && !builder.description.isBlank(),
            "action '" + builder.name + "' has no description; write one line explaining it to "
                + "somebody who does not know what the robot does when it runs");
        require(builder.factory != null, "action '" + builder.name + "' has no command factory");

        this.name = builder.name;
        this.description = builder.description;
        this.params = Collections.unmodifiableList(new ArrayList<>(builder.params));
        this.factory = builder.factory;
    }

    /** Starts an action definition. Add parameters, then {@code build(...)}. */
    public static Builder named(String name, String description) {
        return new Builder(name, description);
    }

    /** The word a routine step writes, e.g. {@code action: Wait(1.5)}. */
    public String name() {
        return name;
    }

    /** One line, in English, for somebody who does not know what this does. */
    public String description() {
        return description;
    }

    /** The parameters this action takes, in the order a step must write them. */
    public List<Param> params() {
        return params;
    }

    /**
     * A FRESH command for this action, with every parameter clamped to its
     * declared range first. See the class comment: this is the enforcement point,
     * not the client, and not the validation pass (which a bug could skip).
     *
     * <p>Building a command does not run it and cannot move anything. The returned
     * command does nothing until the scheduler is handed it, which happens in
     * exactly one place: {@code Robot.autonomousInit}.
     */
    public Command build(double[] requested) {
        double[] resolved = new double[params.size()];
        for (int i = 0; i < resolved.length; i++) {
            Param param = params.get(i);
            // A missing parameter is already a validation error, so this branch is
            // only reached by a caller that skipped validation. Use the declared
            // default rather than throwing: refusing to build one step of an auto
            // that is already running is worse than running the documented value.
            resolved[i] = param.resolve(i < requested.length ? requested[i] : param.defaultValue());
        }
        return factory.apply(resolved);
    }

    void appendJson(StringBuilder out) {
        out.append('{');
        AutoCatalog.jsonString(out, "name", name).append(',');
        AutoCatalog.jsonString(out, "description", description).append(',');
        out.append("\"params\":[");
        for (int i = 0; i < params.size(); i++) {
            if (i > 0) {
                out.append(',');
            }
            params.get(i).appendJson(out);
        }
        out.append("]}");
    }

    /** How a step must be written, e.g. {@code Wait(seconds)}. Used in error messages. */
    public String signature() {
        if (params.isEmpty()) {
            return name;
        }
        StringBuilder out = new StringBuilder(name).append('(');
        for (int i = 0; i < params.size(); i++) {
            if (i > 0) {
                out.append(", ");
            }
            out.append(params.get(i).name());
        }
        return out.append(')').toString();
    }

    private static void require(boolean condition, String message) {
        if (!condition) {
            throw new IllegalArgumentException("[Auto] " + message);
        }
    }

    /** Fluent builder. Parameters are positional, in the order they are added. */
    public static final class Builder {
        private final String name;
        private final String description;
        private final List<Param> params = new ArrayList<>();
        private Function<double[], Command> factory;

        private Builder(String name, String description) {
            this.name = name;
            this.description = description;
        }

        /** Adds a parameter. Order matters: it is the order a step writes them in. */
        public Builder param(String paramName, String unit, double minimum, double maximum,
                double defaultValue, String paramDescription) {
            params.add(new Param(paramName, unit, minimum, maximum, defaultValue, paramDescription));
            return this;
        }

        /** Finishes a parameterized action. The factory must return a FRESH command each call. */
        public AutoAction build(Function<double[], Command> commandFactory) {
            this.factory = commandFactory;
            return new AutoAction(this);
        }

        /** Finishes an action that takes no parameters. Same freshness rule. */
        public AutoAction build(Supplier<Command> commandFactory) {
            return build(ignored -> commandFactory.get());
        }
    }
}
