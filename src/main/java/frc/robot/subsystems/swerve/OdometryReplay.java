package frc.robot.subsystems.swerve;

import java.util.ArrayDeque;
import java.util.Collection;
import java.util.Deque;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

/**
 * Takes a wrong step of a drive motor out of the pose and the heading again.
 *
 * <p>A drive motor that lost power counts from zero, and it can say so later than its wrong
 * count arrives. By then the robot may have steered, turned, or been moved by the tags, so
 * driving the step backward would not undo it. Instead, {@link Swerve} notes here what
 * happened since the first step that is in doubt. When the report comes, all of it is
 * calculated twice, with the step and without it, and the difference is what the step did.
 */
final class OdometryReplay {

    /** A restart can be reported this many loops after the wrong count (0.5 s). */
    static final int LOOPS_IN_DOUBT = 25;

    /** The numbers in Swerve that a wrong step can spoil. */
    static final class State {
        Rotation2d heading; // Swerve.rawGyroRotation
        Rotation2d gyroOffset;
        Rotation2d wheelRotation;
        final Deque<Rotation2d> headingOverWheels;
        Pose2d pose;
        Pose2d wheelOnlyPose;
        private Rotation2d headingInPose; // the heading that the poses have seen last

        State(Rotation2d heading, Rotation2d gyroOffset, Rotation2d wheelRotation,
                Collection<Rotation2d> headingOverWheels, Pose2d pose, Pose2d wheelOnlyPose, Rotation2d headingInPose) {
            this.heading = heading;
            this.gyroOffset = gyroOffset;
            this.wheelRotation = wheelRotation;
            this.headingOverWheels = new ArrayDeque<>(headingOverWheels);
            this.pose = pose;
            this.wheelOnlyPose = wheelOnlyPose;
            this.headingInPose = headingInPose;
        }

        private State copy() {
            return new State(heading, gyroOffset, wheelRotation, headingOverWheels, pose, wheelOnlyPose, headingInPose);
        }

        private void move(Twist2d wheels) {
            double turn = heading.minus(headingInPose).getRadians();
            Pose2d moved = Pose2d.kZero.exp(new Twist2d(wheels.dx, wheels.dy, turn));
            Rotation2d turned = heading.minus(headingInPose);
            pose = new Pose2d(pose.getTranslation().plus(moved.getTranslation().rotateBy(pose.getRotation())),
                pose.getRotation().plus(turned));
            wheelOnlyPose = new Pose2d(
                wheelOnlyPose.getTranslation().plus(moved.getTranslation().rotateBy(wheelOnlyPose.getRotation())),
                wheelOnlyPose.getRotation().plus(turned));
            headingInPose = heading;
        }
    }

    private interface Event { void apply(State s); }

    private record Noted(int loop, Event event) {}

    /** One odometry sample. */
    private final class Step implements Event {
        final SwerveModulePosition[] deltas;
        final double[] doubtfulMeters;
        final Rotation2d gyroYaw; // null while the heading comes from the wheels

        Step(SwerveModulePosition[] deltas, double[] doubtfulMeters, Rotation2d gyroYaw) {
            this.deltas = deltas;
            this.doubtfulMeters = doubtfulMeters;
            this.gyroYaw = gyroYaw;
        }

        @Override
        public void apply(State s) {
            Twist2d wheels = kinematics.toTwist2d(deltas);
            Rotation2d turn = new Rotation2d(wheels.dtheta);
            s.wheelRotation = s.wheelRotation.plus(turn);
            s.heading = gyroYaw != null ? gyroYaw.plus(s.gyroOffset) : s.heading.plus(turn);
            s.move(wheels);
        }

        boolean takeBack(int module) {
            if (doubtfulMeters[module] == 0.0) {
                return false;
            }
            deltas[module] = new SwerveModulePosition(
                deltas[module].distanceMeters - doubtfulMeters[module], deltas[module].angle);
            doubtfulMeters[module] = 0.0;
            return true;
        }
    }

    /** The tags moved the pose a part of the way to where they see the robot. */
    private static final class Shift implements Event {
        Translation2d by;
        double turnRad;
        final double part; // 1 is the whole way; NaN when nobody said how much it is
        final double turnPart;
        private Pose2d withTheStep; // the pose just before it, while the step was still in it

        Shift(Translation2d by, double turnRad, double part, double turnPart) {
            this.by = by;
            this.turnRad = turnRad;
            this.part = part;
            this.turnPart = turnPart;
        }

        @Override
        public void apply(State s) {
            if (withTheStep == null) {
                withTheStep = s.pose;
            } else {
                // Going a part of the way also took the same part of the wrong step out.
                Translation2d error = withTheStep.getTranslation().minus(s.pose.getTranslation());
                double size = error.getNorm();
                double repaired = !Double.isNaN(part) ? part : size > 0.0 ? Math.min(1.0, by.getNorm() / size) : 0.0;
                by = by.plus(error.times(repaired));
                turnRad += turnPart * withTheStep.getRotation().minus(s.pose.getRotation()).getRadians();
                withTheStep = null;
            }
            s.pose = new Pose2d(s.pose.getTranslation().plus(by), s.pose.getRotation().plus(new Rotation2d(turnRad)));
        }
    }

    private final SwerveDriveKinematics kinematics;
    private final int headingsToRemember;
    private final Deque<Noted> events = new ArrayDeque<>();
    private State start; // everything before the first event; null while no step is in doubt
    private int loops = 0;
    private int lastDoubt = 0;
    private double doubtSince; // when the first step that is in doubt came, in seconds

    OdometryReplay(SwerveDriveKinematics kinematics, int headingsToRemember) {
        this.kinematics = kinematics;
        this.headingsToRemember = headingsToRemember;
    }

    /** Call once per loop, before anything else. */
    void nextLoop() {
        loops++;
        if (start != null && loops - lastDoubt > LOOPS_IN_DOUBT) {
            forget();
        }
        // What is older than that stays as it is.
        while (!events.isEmpty() && loops - events.peekFirst().loop() > LOOPS_IN_DOUBT) {
            events.removeFirst().event().apply(start);
        }
    }

    /** The whole pose was set, so nothing of an old step is left in it. */
    void forget() {
        start = null;
        events.clear();
    }

    /** A step came that can still turn out to be wrong. {@code before} is everything just before it. */
    void doubt(State before, double time) {
        if (start == null) {
            start = before;
            doubtSince = time;
        }
        lastDoubt = loops;
    }

    private void note(Event event) {
        if (start != null) {
            events.addLast(new Noted(loops, event));
        }
    }

    /** A camera frame from before the step did not see it, so it repairs nothing of it. */
    boolean isOlderThanTheStep(double frameTime) { return start != null && frameTime < doubtSince; }

    void step(SwerveModulePosition[] deltas, double[] doubtfulMeters, Rotation2d gyroYaw) {
        note(new Step(deltas.clone(), doubtfulMeters.clone(), gyroYaw));
    }

    /** The gyro restarted: the heading goes back to the oldest one that is remembered. */
    void headingFromMemory() {
        note(s -> s.heading = s.headingOverWheels.isEmpty() ? s.heading : s.headingOverWheels.peekFirst().plus(s.wheelRotation));
    }

    /** The heading comes from the gyro again, in this loop already. */
    void headingFromGyro(Rotation2d yaw) { note(s -> s.heading = yaw.plus(s.gyroOffset)); }

    /** The gyro goes on from the heading of now. */
    void gyroFollowsHeading(Rotation2d yaw) { note(s -> s.gyroOffset = s.heading.minus(yaw)); }

    /** The pose was updated without a new sample. */
    void headingIntoPose() { note(s -> s.move(new Twist2d())); }

    void rememberHeading() {
        note(s -> {
            s.headingOverWheels.addLast(s.heading.minus(s.wheelRotation));
            if (s.headingOverWheels.size() > headingsToRemember) {
                s.headingOverWheels.removeFirst();
            }
        });
    }

    /** The driver set the heading. The position stays what it was, so a wrong one stays wrong. */
    void headingWasSet(Rotation2d fieldHeading) {
        note(s -> {
            s.headingOverWheels.clear();
            s.pose = new Pose2d(s.pose.getTranslation(), fieldHeading);
            s.wheelOnlyPose = s.pose;
            s.headingInPose = s.heading;
        });
    }

    /** The parts say how far it went toward what the tags see: 1 is the whole way, NaN is unknown. */
    void shifted(Pose2d from, Pose2d to, double part, double turnPart) {
        note(new Shift(to.getTranslation().minus(from.getTranslation()),
            to.getRotation().minus(from.getRotation()).getRadians(), part, turnPart));
    }

    /**
     * Takes the doubtful steps of this module out.
     *
     * @param now everything as it is now; it is changed to what it would be without them
     * @return false when there was none
     */
    boolean takeBack(int module, State now) {
        if (start == null) {
            return false;
        }
        State with = replay();
        boolean found = false;
        for (Noted noted : events) {
            found |= noted.event() instanceof Step step && step.takeBack(module);
        }
        State without = replay(); // always, because it also ends what the first one began
        if (!found) {
            return false;
        }
        now.heading = now.heading.plus(without.heading.minus(with.heading));
        now.gyroOffset = now.gyroOffset.plus(without.gyroOffset.minus(with.gyroOffset));
        now.wheelRotation = now.wheelRotation.plus(without.wheelRotation.minus(with.wheelRotation));
        now.headingOverWheels.clear();
        now.headingOverWheels.addAll(without.headingOverWheels);
        now.pose = corrected(now.pose, with.pose, without.pose);
        now.wheelOnlyPose = corrected(now.wheelOnlyPose, with.wheelOnlyPose, without.wheelOnlyPose);
        return true;
    }

    private State replay() {
        State s = start.copy();
        for (Noted noted : events) {
            noted.event().apply(s);
        }
        return s;
    }

    private static Pose2d corrected(Pose2d pose, Pose2d with, Pose2d without) {
        return new Pose2d(pose.getTranslation().plus(without.getTranslation().minus(with.getTranslation())),
            pose.getRotation().plus(without.getRotation().minus(with.getRotation())));
    }
}