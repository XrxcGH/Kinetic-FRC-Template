package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Constants;
import frc.robot.Constants.Hardware;
import frc.robot.Constants.VisionConstants;
import frc.robot.hardware.VisionBackend;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.TunableSpec;

/**
 * EXAMPLE SUBSYSTEM (state-based + AdvantageKit IO): AprilTag pose estimation
 * fused into the swerve odometry.
 *
 * EVERY rejected frame carries a NAMED REASON, counted per reason and logged
 * with the accepted AND rejected poses - so "vision is broken" becomes "camera 0
 * rejected 340 frames for OUT_OF_BOUNDS", answerable from any log. The
 * rotating-too-fast gate lives HERE (not buried inside the drivetrain) for the
 * same reason, which also makes {@link #hasRecentFix()} count only measurements
 * that actually reached the pose estimator.
 *
 * <p>WHEN THE TAGS DISAGREE WITH THE POSE. Fusing a frame only nudges the pose a
 * little, so a pose that is meters wrong is never fixed that way. Instead, once
 * {@link VisionConstants#SNAP_FRAMES} frames in a row show the same other place,
 * the pose is reset to it (see {@link #snapToTags}).
 *
 * Backend (Limelight vs PhotonVision) is chosen by one constant,
 * {@link Hardware#VISION}, which selects the IO in RobotContainer.
 */
public class Vision {

    /** Why a frame did not reach the pose estimator. Logged per camera. */
    public enum RejectReason {
        NONE, NO_OBSERVATION, DUPLICATE_FRAME, STALE_TIMESTAMP,
        TOO_FAR, OUT_OF_BOUNDS, ROTATING_TOO_FAST, POSE_JUMP,
        AMBIGUOUS, BAD_HEIGHT, NOT_A_NUMBER, FUTURE_TIMESTAMP
    }

    private final Swerve swerve;
    private final VisionIO io;
    private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

    private boolean sawTargetThisLoop = false;
    private int acceptedThisLoop = 0;
    private double lastFixTimestamp = Double.NEGATIVE_INFINITY;
    private double[] lastJudgedTimestamps = new double[0];
    private final int[] rejectCounts = new int[RejectReason.values().length];
    private int[][] rejectCountsPerCamera = new int[0][];
    private String[] lastRejectReasons = new String[0];
    private Pose2d[] acceptedPoses = new Pose2d[0];
    private Pose2d[] rejectedPoses = new Pose2d[0];
    // While DISABLED, heading trust waits for two CONSECUTIVE loops with a fix so
    // a single ambiguous MegaTag1 flicker cannot flip the seeded heading.
    private int disabledFixStreak = 0;

    // Frames in a row that were rejected as POSE_JUMP and agree with each other.
    private int agreeingJumps = 0;
    private Translation2d firstJump = new Translation2d(); // first of them, minus the pose at that time
    private Translation2d lastJump = new Translation2d();  // the same for the latest one
    private double firstJumpTime = Double.NEGATIVE_INFINITY;
    private boolean easing = false; // moving the pose to the tags slowly, in autonomous
    private Pose2d lastJumpPose = new Pose2d();
    private double lastJumpTime = Double.NEGATIVE_INFINITY;
    private boolean jumpsWhileDisabled = false;
    private int poseRepairs = 0; // of the swerve, when the last frame was judged
    private int snapCount = 0;

    // ------------------------------------------------------------------
    // LIVE TUNABLES. Every one of these is a GATE or a TRUST number - a
    // threshold this code compares a camera frame against - and not a
    // description of the robot. The camera names, the field layout choice and
    // the robot-to-camera mountings are the descriptions, and they are FIXED:
    // a mounting nudged from a dashboard moves the whole robot on the field map
    // and looks exactly like a vision problem. See the comments beside them in
    // VisionConstants.
    //
    // Read straight through get() at the point of use rather than being pushed
    // anywhere, because there is no hardware to re-configure: get() is what
    // applies the clamp and the lockouts, so a gate is always judged against a
    // value the robot has accepted.
    //
    // When something here is set wrong, Vision/LastRejectReasons names the gate
    // that is throwing frames away. Read that first, then move the matching
    // number.
    // ------------------------------------------------------------------
    private static final String GROUP = "Seeing the field";

    private final LoggedTunableNumber maxAngularSpeed = new LoggedTunableNumber(
        TunableSpec.number("Vision/MaxAngularSpeed", VisionConstants.MAX_ANGULAR_SPEED_FOR_VISION)
            .label("Vision: ignore the cameras while spinning faster than")
            .group(GROUP)
            .unit("radians per second")
            .range(0.25, 12.0)
            .step(0.25)
            .constant("VisionConstants.MAX_ANGULAR_SPEED_FOR_VISION")
            .describe("A spinning robot smears the picture, so tag solves taken while turning "
                    + "fast are thrown away. About 6 is one full turn per second. Lower it if "
                    + "the robot pose lurches during a fast spin; raise it if the cameras stop "
                    + "helping any time the robot turns.")
            .build());
    private final LoggedTunableNumber maxTagDistance = new LoggedTunableNumber(
        TunableSpec.number("Vision/MaxTagDistance", VisionConstants.MAX_TAG_DISTANCE_METERS)
            .label("Vision: ignore tags further away than")
            .group(GROUP)
            .unit("meters")
            .range(1.0, 12.0)
            .step(0.25)
            .constant("VisionConstants.MAX_TAG_DISTANCE_METERS")
            .describe("A tag seen from across the field is a few pixels wide, and a few pixels "
                    + "of error is a meter of robot. Lower it if distant tags are dragging the "
                    + "pose around; raise it only if the robot is starved of tags.")
            .build());
    private final LoggedTunableNumber maxAmbiguity = new LoggedTunableNumber(
        TunableSpec.number("Vision/MaxAmbiguity", VisionConstants.MAX_POSE_AMBIGUITY)
            .label("Vision: reject a lone tag more confusing than")
            .group(GROUP)
            .unit("fraction, 0 to 1")
            .range(0.01, 1.0)
            .step(0.01)
            .constant("VisionConstants.MAX_POSE_AMBIGUITY")
            .describe("A single tag seen head-on has two mirror-image answers and the camera "
                    + "cannot always tell them apart. This is how confused it is allowed to be "
                    + "before the frame is thrown away. Lower is stricter.")
            .build());
    private final LoggedTunableNumber maxObservationAge = new LoggedTunableNumber(
        TunableSpec.number("Vision/MaxObservationAge", VisionConstants.MAX_OBSERVATION_AGE_SEC)
            .label("Vision: ignore pictures older than")
            .group(GROUP)
            .unit("seconds")
            .range(0.05, 1.5)
            .step(0.05)
            .constant("VisionConstants.MAX_OBSERVATION_AGE_SEC")
            .describe("A frame that took too long to arrive says where the robot WAS, not "
                    + "where it is. The pose estimator only remembers about a second and a "
                    + "half of history, so nothing older than that can be used at all.")
            .build());
    private final LoggedTunableNumber recentFixSeconds = new LoggedTunableNumber(
        TunableSpec.number("Vision/RecentFixSeconds", VisionConstants.RECENT_FIX_SECONDS)
            .label("Vision: how long a fix counts as recent")
            .group(GROUP)
            .unit("seconds")
            .range(0.25, 10.0)
            .step(0.25)
            .constant("VisionConstants.RECENT_FIX_SECONDS")
            .describe("How long after the last accepted tag sighting the robot still believes "
                    + "it knows where it is. Autonomous uses it to decide whether to trust the "
                    + "camera-found starting pose or fall back to the one drawn in the path.")
            .build());

    // ---- The gross-outlier gate, and its escape hatch ----
    private final LoggedTunableNumber maxPoseJumpMulti = new LoggedTunableNumber(
        TunableSpec.number("Vision/MaxPoseJumpMulti", VisionConstants.MAX_POSE_JUMP_MULTI_METERS)
            .label("Vision: biggest jump allowed from several tags")
            .group(GROUP)
            .unit("meters")
            .range(0.1, 5.0)
            .step(0.05)
            .constant("VisionConstants.MAX_POSE_JUMP_MULTI_METERS")
            .describe("How far a frame that saw two or more tags may disagree with where the "
                    + "robot already thinks it is before it is thrown away. It is the more "
                    + "generous of the two because several tags are hard to get badly wrong: "
                    + "when such a frame disagrees, it is usually the wheels that were wrong.")
            .build());
    private final LoggedTunableNumber maxPoseJumpSingle = new LoggedTunableNumber(
        TunableSpec.number("Vision/MaxPoseJumpSingle", VisionConstants.MAX_POSE_JUMP_SINGLE_METERS)
            .label("Vision: biggest jump allowed from one tag")
            .group(GROUP)
            .unit("meters")
            .range(0.1, 5.0)
            .step(0.05)
            .constant("VisionConstants.MAX_POSE_JUMP_SINGLE_METERS")
            .describe("The same allowance for a frame that only saw one tag. Lower it if the "
                    + "robot icon teleports around the field view.")
            .build());
    private final LoggedTunableNumber poseJumpBypassSec = new LoggedTunableNumber(
        TunableSpec.number("Vision/PoseJumpBypassSec", VisionConstants.POSE_JUMP_BYPASS_SEC)
            .label("Vision: give up on the jump check after")
            .group(GROUP)
            .unit("seconds")
            .range(0.25, 10.0)
            .step(0.25)
            .constant("VisionConstants.POSE_JUMP_BYPASS_SEC")
            .describe("Without this the jump check is a trap: put the robot down somewhere the "
                    + "code did not expect and every frame looks too far, so nothing is ever "
                    + "accepted and it can never find itself. After this long with nothing "
                    + "accepted, several frames in a row that agree with each other snap the "
                    + "robot into place. That never happens during autonomous: there "
                    + "a small error is corrected slowly, and a big one stops the auto much sooner than this.")
            .build());

    // ---- How much to trust the cameras, versus the wheels and the gyro ----
    // The pose estimator wants a standard deviation per axis, which is not a
    // thing a person can drag. What a person means is "trust the camera more" or
    // "trust its heading less", so each matrix is published as its POSITION half
    // and its HEADING half, and BIGGER MEANS TRUSTED LESS.
    private final LoggedTunableNumber singleTagPositionTrust = trust(
        "Vision/SingleTagPositionTrust", VisionConstants.SINGLE_TAG_STD_DEVS.get(0, 0),
        "one tag", "position", "meters", 20.0,
        "VisionConstants.SINGLE_TAG_STD_DEVS",
        "How much the robot doubts a one-tag sighting of WHERE it is. BIGGER means trusted "
            + "LESS. Raise it if the robot creeps around while sitting still; lower it if "
            + "vision barely moves the pose at all.");
    private final LoggedTunableNumber singleTagHeadingTrust = trust(
        "Vision/SingleTagHeadingTrust", VisionConstants.SINGLE_TAG_STD_DEVS.get(2, 0),
        "one tag", "heading", "radians", 40.0,
        "VisionConstants.SINGLE_TAG_STD_DEVS",
        "How much the robot doubts a one-tag sighting of WHICH WAY it is facing. BIGGER means "
            + "trusted LESS. Heading from a single tag is the least reliable thing a camera "
            + "reports, which is why this ships higher than the position number.");
    private final LoggedTunableNumber multiTagPositionTrust = trust(
        "Vision/MultiTagPositionTrust", VisionConstants.MULTI_TAG_STD_DEVS.get(0, 0),
        "several tags", "position", "meters", 10.0,
        "VisionConstants.MULTI_TAG_STD_DEVS",
        "The same doubt for a sighting that used two or more tags, which is far better "
            + "evidence. BIGGER means trusted LESS.");
    private final LoggedTunableNumber multiTagHeadingTrust = trust(
        "Vision/MultiTagHeadingTrust", VisionConstants.MULTI_TAG_STD_DEVS.get(2, 0),
        "several tags", "heading", "radians", 20.0,
        "VisionConstants.MULTI_TAG_STD_DEVS",
        "The same heading doubt for a sighting that used two or more tags. BIGGER means "
            + "trusted LESS.");

    /** One half of one trust matrix. See the block comment above. */
    private static LoggedTunableNumber trust(String key, double shipped, String tags,
            String axis, String unit, double ceiling, String constant, String description) {
        return new LoggedTunableNumber(
            TunableSpec.number(key, shipped)
                .label("Vision: doubt in " + axis + " from " + tags)
                .group(GROUP)
                // The floor is not zero on purpose: zero doubt tells the pose
                // estimator the camera is perfect, and it then ignores the wheels
                // and the gyro entirely.
                .range(0.01, ceiling)
                .unit(unit + " of doubt (bigger = trusted less)")
                .step(0.01)
                .constant(constant)
                .describe(description)
                .build());
    }

    public Vision(Swerve swerve, VisionIO io) {
        this.swerve = swerve;
        this.io = io;
    }

    public void periodic() {
        // The one vision tunable that has to reach the backend rather than being
        // read here: only the IO can see a per-tag ambiguity number.
        if (maxAmbiguity.hasChanged()) {
            io.setMaxPoseAmbiguity(maxAmbiguity.get());
        }
        io.updateInputs(inputs);
        Logger.processInputs("Vision", inputs);

        int cameras = inputs.hasObservation.length;
        if (lastJudgedTimestamps.length != cameras) {
            lastJudgedTimestamps = new double[cameras];
            lastRejectReasons = new String[cameras];
            rejectCountsPerCamera = new int[cameras][RejectReason.values().length];
        }

        boolean disabled = DriverStation.isDisabled();
        double now = Timer.getTimestamp();
        double omega = Math.abs(swerve.getRobotRelativeSpeeds().omegaRadiansPerSecond);
        // Where the estimator already thinks the robot is, read ONCE so every
        // camera this loop is judged against the same belief.
        Pose2d currentPose = swerve.getPose();
        if (disabled != jumpsWhileDisabled || poseRepairs != swerve.getPoseRepairs()) {
            // The two modes trust different things (see snapToTags), so do not mix their frames.
            // After a repair by the swerve, the frames before it were compared with a wrong pose.
            agreeingJumps = 0;
            easing = false;
            jumpsWhileDisabled = disabled;
            poseRepairs = swerve.getPoseRepairs();
        }
        List<Pose2d> accepted = new ArrayList<>();
        List<Pose2d> rejected = new ArrayList<>();

        sawTargetThisLoop = false;
        acceptedThisLoop = 0;
        boolean freshObservationRejected = false;
        for (int i = 0; i < cameras; i++) {
            if (i < inputs.cameraSeesTarget.length && inputs.cameraSeesTarget[i]) {
                sawTargetThisLoop = true;
            }

            RejectReason reason = classify(i, now, omega, currentPose, disabled);
            if (reason != RejectReason.DUPLICATE_FRAME || lastRejectReasons[i] == null) {
                lastRejectReasons[i] = reason.name(); // a repeat of a frame keeps that frame's verdict
            }
            if (inputs.hasObservation[i]) { // judged once, also when it was refused
                lastJudgedTimestamps[i] = inputs.observationTimestamp[i];
            }
            if (reason != RejectReason.NONE) {
                // Only frames are counted, and each one once. A loop without a new frame is not a rejection.
                if (reason != RejectReason.NO_OBSERVATION && reason != RejectReason.DUPLICATE_FRAME) {
                    rejectCounts[reason.ordinal()]++;
                    int count = ++rejectCountsPerCamera[i][reason.ordinal()];
                    Logger.recordOutput("Vision/Camera" + i + "/Rejected/" + reason, count);
                }
                if (inputs.hasObservation[i] && reason != RejectReason.NOT_A_NUMBER) {
                    rejected.add(observationPose(i));
                }
                // NO_OBSERVATION / DUPLICATE_FRAME carry no NEW information -
                // only a fresh frame rejected on QUALITY grounds should break
                // the disabled heading-trust streak below.
                if (reason != RejectReason.NO_OBSERVATION && reason != RejectReason.DUPLICATE_FRAME) {
                    freshObservationRejected = true;
                }
                if (reason == RejectReason.POSE_JUMP) {
                    noteJump(observationPose(i), currentPose, now);
                }
                continue;
            }

            Pose2d pose = observationPose(i);
            swerve.addVisionMeasurement(pose, inputs.observationTimestamp[i],
                stdDevs(inputs.observationTagCount[i], inputs.observationAvgTagDist[i], disabled));
            accepted.add(pose);
            acceptedThisLoop++;
            agreeingJumps = 0; // a frame that agrees with the pose ends the argument
        }

        acceptedPoses = accepted.toArray(new Pose2d[0]);
        rejectedPoses = rejected.toArray(new Pose2d[0]);
        if (acceptedThisLoop > 0) {
            // Timer.getTimestamp() (NOT getFPGATimestamp) follows AdvantageKit's
            // deterministic time source, so the recent-fix window replays correctly.
            lastFixTimestamp = now;
        }
        // Streak counts consecutive FRESH FRAMES fused (not consecutive robot
        // loops): cameras run slower than the 50 Hz loop, so loops with no new
        // frame (NO_OBSERVATION / DUPLICATE_FRAME) must not reset it - a 22 fps
        // Limelight would otherwise never reach two "consecutive" fixes and the
        // disabled heading correction would never engage.
        if (!disabled) {
            disabledFixStreak = 0;
        } else if (acceptedThisLoop > 0) {
            disabledFixStreak++;
        } else if (freshObservationRejected) {
            disabledFixStreak = 0;
        }

        // Never snap in autonomous: a path follower would lunge at the new error.
        // A small one is corrected slowly, and RobotContainer stops the auto on a big one.
        if (DriverStation.isAutonomousEnabled()) {
            easeToTags();
        } else {
            easing = false;
            if (isPoseWrong()) {
                snapToTags();
            }
        }
    }

    /** In autonomous: moves the pose toward the tags at AUTO_CORRECTION_MPS, so the robot follows gently. */
    private void easeToTags() {
        double left = lastJump.getNorm();
        easing = isPoseDisputed() && left <= VisionConstants.MAX_AUTO_CORRECTION_METERS
            && left > VisionConstants.AUTO_CORRECTION_DONE_METERS;
        if (!easing) {
            return;
        }
        double part = Math.min(1.0, VisionConstants.AUTO_CORRECTION_MPS * Constants.LOOP_PERIOD_SECS / left);
        Translation2d step = lastJump.times(part);
        swerve.shiftPose(step, part);
        lastJump = lastJump.minus(step);
        firstJump = firstJump.minus(step); // later frames are compared with this
    }

    /** Counts frames in a row that put the robot in the same other place. */
    private void noteJump(Pose2d seen, Pose2d currentPose, double now) {
        // Compared as "how far off", not "where", so a driving robot's frames agree too.
        Translation2d jump = seen.getTranslation().minus(currentPose.getTranslation());
        boolean agrees = agreeingJumps > 0
            && now - lastJumpTime <= recentFixSeconds.get()
            && jump.getDistance(firstJump) <= VisionConstants.SNAP_AGREEMENT_METERS
            // Only while disabled do both backends give a heading from the tags.
            && (!jumpsWhileDisabled || headingApartDeg(seen, lastJumpPose) <= VisionConstants.MAX_HEADING_JUMP_DEG);
        if (!agrees) {
            agreeingJumps = 0;
            firstJump = jump;
            firstJumpTime = now;
        }
        agreeingJumps++;
        lastJump = jump;
        lastJumpPose = seen;
        lastJumpTime = now;
    }

    private static double headingApartDeg(Pose2d a, Pose2d b) {
        return Math.abs(a.getRotation().minus(b.getRotation()).getDegrees());
    }

    /**
     * True while the last {@link VisionConstants#SNAP_FRAMES} frames, or more, all
     * put the robot in the same place and that is not where the pose says it is.
     */
    @AutoLogOutput(key = "Vision/PoseDisputed")
    public boolean isPoseDisputed() {
        return agreeingJumps >= VisionConstants.SNAP_FRAMES
            && Timer.getTimestamp() - lastJumpTime <= recentFixSeconds.get();
    }

    /**
     * Disputed for longer than POSE_JUMP_BYPASS_SEC. In autonomous only a big error
     * counts, because {@link #easeToTags} corrects a small one, but it counts sooner.
     */
    @AutoLogOutput(key = "Vision/PoseWrong")
    public boolean isPoseWrong() {
        if (DriverStation.isAutonomousEnabled()) {
            return isPoseDisputed() && lastJump.getNorm() > VisionConstants.MAX_AUTO_CORRECTION_METERS
                && Timer.getTimestamp() - firstJumpTime >= VisionConstants.AUTO_STOP_SEC;
        }
        // Enabled, the time runs from the first frame that disagreed. While disabled
        // nothing drives, so a robot that has seen no tag yet is placed without a wait.
        double since = jumpsWhileDisabled ? lastFixTimestamp : firstJumpTime;
        return isPoseDisputed() && Timer.getTimestamp() - since > poseJumpBypassSec.get();
    }

    /** Believes the tags at once if they dispute the pose. RobotContainer calls it as autonomous starts. */
    public void snapIfDisputed() {
        if (isPoseDisputed()) {
            snapToTags();
        }
    }

    /**
     * Resets the pose to where the tags put the robot. While disabled that includes
     * the heading, which then comes from the tags. While enabled the heading stays
     * the gyro's: the Limelight only repeats the heading it was given, and a
     * driver's "forward" must not turn in the middle of a match.
     */
    private void snapToTags() {
        Pose2d from = swerve.getPose();
        Pose2d to = jumpsWhileDisabled ? lastJumpPose
            : new Pose2d(lastJumpPose.getTranslation(), from.getRotation());
        if (jumpsWhileDisabled) {
            swerve.resetPose(to);
        } else {
            swerve.shiftPose(to.getTranslation().minus(from.getTranslation()), 1.0);
        }
        agreeingJumps = 0;
        lastFixTimestamp = Timer.getTimestamp();
        snapCount++;
        DriverStation.reportWarning(String.format(java.util.Locale.ROOT, "[Vision] The tags agree that the robot is "
            + "somewhere else. The pose moved %.1f m, to (%.1f, %.1f). If the robot is not there, a camera's mounting "
            + "numbers in VisionConstants are wrong.",
            from.getTranslation().getDistance(to.getTranslation()), to.getX(), to.getY()), false);
    }

    /** How often the pose was snapped to the tags since boot. */
    @AutoLogOutput(key = "Vision/SnapCount")
    public int getSnapCount() { return snapCount; }

    /** Applies every filter in order and names the first one that fails. */
    private RejectReason classify(int i, double now, double omega, Pose2d currentPose, boolean disabled) {
        if (!inputs.hasObservation[i]) {
            return RejectReason.NO_OBSERVATION;
        }
        if (inputs.observationTimestamp[i] == lastJudgedTimestamps[i]) {
            // Cameras run slower than the robot loop; re-fusing the same frame
            // every loop would double-weight it in the estimator, and counting a
            // rejected one again would let a single wrong frame agree with itself.
            return RejectReason.DUPLICATE_FRAME;
        }
        if (now - inputs.observationTimestamp[i] > maxObservationAge.get()) {
            return RejectReason.STALE_TIMESTAMP;
        }
        if (inputs.observationTimestamp[i] - now > VisionConstants.MAX_FUTURE_SEC) {
            return RejectReason.FUTURE_TIMESTAMP;
        }
        // Every comparison with NaN is false, so it would pass all the checks below
        // and make the pose NaN for the rest of the match.
        if (!Double.isFinite(inputs.observationXMeters[i]) || !Double.isFinite(inputs.observationYMeters[i])
                || !Double.isFinite(inputs.observationThetaRad[i]) || !Double.isFinite(inputs.observationAvgTagDist[i])
                || !Double.isFinite(inputs.observationTimestamp[i])) {
            return RejectReason.NOT_A_NUMBER;
        }
        if (i < inputs.observationAmbiguous.length && inputs.observationAmbiguous[i]) {
            return RejectReason.AMBIGUOUS;
        }
        if (i < inputs.observationHeightMeters.length
                && !(Math.abs(inputs.observationHeightMeters[i]) <= VisionConstants.MAX_POSE_HEIGHT_METERS)) {
            return RejectReason.BAD_HEIGHT;
        }
        if (inputs.observationAvgTagDist[i] > maxTagDistance.get()) {
            return RejectReason.TOO_FAR;
        }
        double margin = 0.5;
        if (inputs.observationXMeters[i] < -margin
                || inputs.observationXMeters[i] > VisionConstants.FIELD_LAYOUT.getFieldLength() + margin
                || inputs.observationYMeters[i] < -margin
                || inputs.observationYMeters[i] > VisionConstants.FIELD_LAYOUT.getFieldWidth() + margin) {
            return RejectReason.OUT_OF_BOUNDS;
        }
        if (omega > maxAngularSpeed.get()) {
            // Fast rotation smears the estimate. Gated HERE (not in the swerve)
            // so the rejection is observable and counted like every other.
            return RejectReason.ROTATING_TOO_FAST;
        }
        // Gross-outlier gate. Every filter above asks whether this frame looks
        // good on its own; this one asks whether it agrees with where the robot
        // already is, which is the only check that catches a confident but wrong
        // solve. One bad frame should never teleport the robot.
        //
        // The bypass is what stops the gate becoming a trap. Set the robot down
        // a few meters from where odometry was seeded and every frame is "too
        // far", so every frame is rejected, nothing is ever accepted, and the
        // pose can never be corrected. After POSE_JUMP_BYPASS_SEC with nothing
        // accepted, frames that agree with each other move the pose instead (see
        // snapToTags). While disabled, the first tags the robot sees place it after
        // SNAP_FRAMES frames, without the wait. In autonomous see easeToTags.
        Pose2d seen = observationPose(i);
        double jump = currentPose.getTranslation().getDistance(seen.getTranslation());
        // Multi-tag earns double the allowance because it is much harder to
        // get badly wrong: when it disagrees with odometry by a meter it is
        // usually odometry that drifted and vision that is right.
        double allowed = inputs.observationTagCount[i] >= 2
            ? maxPoseJumpMulti.get()
            : maxPoseJumpSingle.get();
        if (DriverStation.isAutonomousEnabled()) {
            // Two tags are believed so strongly that the pose would jump, and the robot
            // with it. While the pose is moved slowly, no frame may finish it in one step.
            allowed = easing ? VisionConstants.AUTO_CORRECTION_DONE_METERS
                : Math.min(allowed, maxPoseJumpSingle.get());
        }
        if (jump > allowed) {
            return RejectReason.POSE_JUMP;
        }
        // The right place but facing the wrong way is just as wrong for an auto.
        // Only while disabled do both backends give a heading from the tags.
        if (disabled && headingApartDeg(seen, currentPose) > VisionConstants.MAX_HEADING_JUMP_DEG) {
            return RejectReason.POSE_JUMP;
        }
        return RejectReason.NONE;
    }

    private Pose2d observationPose(int i) {
        return new Pose2d(inputs.observationXMeters[i], inputs.observationYMeters[i],
            new Rotation2d(inputs.observationThetaRad[i]));
    }

    private Matrix<N3, N1> stdDevs(int tagCount, double avgDist, boolean disabled) {
        boolean multi = tagCount >= 2;
        double position = multi ? multiTagPositionTrust.get() : singleTagPositionTrust.get();
        double heading = multi ? multiTagHeadingTrust.get() : singleTagHeadingTrust.get();
        double scale = 1.0 + (avgDist * avgDist) / 30.0;
        // The heading comes from the tags only while DISABLED, after two fixes in a row: that
        // is how the robot learns where it stands before a match. While enabled the gyro
        // keeps it, with every backend. The driver's "forward" must not turn in a match, and
        // a Limelight only repeats the heading it was given (MegaTag2), so using that one
        // would let vision correct its own input.
        boolean trustHeading = disabled && disabledFixStreak >= 1;
        double theta = trustHeading ? heading * scale : Swerve.IGNORED_HEADING;
        // x and y share one control: nobody has ever wanted to trust a camera
        // sideways more than forwards, and two knobs that must move together are
        // a knob somebody forgets to move.
        return VecBuilder.fill(position * scale, position * scale, theta);
    }

    @AutoLogOutput(key = "Vision/HasTarget")
    public boolean hasTarget() { return sawTargetThisLoop; }

    @AutoLogOutput(key = "Vision/AcceptedMeasurements")
    public int getAcceptedMeasurements() { return acceptedThisLoop; }

    /** Poses fused into the estimator this loop (drag onto the field in AScope). */
    @AutoLogOutput(key = "Vision/AcceptedPoses")
    public Pose2d[] getAcceptedPoses() { return acceptedPoses; }

    /** Poses REJECTED this loop - pair with the reasons below for triage. */
    @AutoLogOutput(key = "Vision/RejectedPoses")
    public Pose2d[] getRejectedPoses() { return rejectedPoses; }

    /** Each camera's most recent filter outcome, by name. */
    @AutoLogOutput(key = "Vision/LastRejectReasons")
    public String[] getLastRejectReasons() { return lastRejectReasons; }

    /** Cumulative rejects, indexed by {@link RejectReason} ordinal. */
    @AutoLogOutput(key = "Vision/RejectCounts")
    public int[] getRejectCounts() { return rejectCounts.clone(); }

    /** True when camera {@code i}'s link is up (for the Dashboard alerts). */
    public boolean isCameraConnected(int i) {
        return i < inputs.cameraConnected.length && inputs.cameraConnected[i];
    }

    /** The name of camera {@code i}, as typed in VisionConstants. */
    public String getCameraName(int i) {
        String[] names = Hardware.VISION == VisionBackend.PHOTONVISION
            ? VisionConstants.PHOTON_CAMERA_NAMES : VisionConstants.LIMELIGHT_NAMES;
        return i < names.length ? names[i] : "camera " + i;
    }

    public int getCameraCount() {
        return inputs.cameraConnected.length;
    }

    /**
     * True if a tag-based pose fix was accepted within the last
     * {@link VisionConstants#RECENT_FIX_SECONDS}. Autonomous uses this to decide
     * whether the current (vision-seeded) pose can be trusted instead of resetting
     * to the path's nominal start pose - see {@code RobotContainer}. Counts only
     * measurements that passed EVERY gate, the jump gate included, so true means
     * the tags AGREE with the pose. It is false while they dispute it.
     */
    @AutoLogOutput(key = "Vision/HasRecentFix")
    public boolean hasRecentFix() {
        return Timer.getTimestamp() - lastFixTimestamp <= recentFixSeconds.get() && !isPoseDisputed();
    }

    public String getBackendName() { return Hardware.VISION.name(); }
}
