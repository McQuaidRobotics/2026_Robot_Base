package igknighters.util;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.ArrayDeque;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Where the robot will be a moment from now: for aiming while moving (where will we be when the
 * game piece leaves?) or covering for lag. Ported from 2026's RobotPosePredictor.
 *
 * <h2>How</h2>
 *
 * <pre>
 *   every loop:   update(pose, field-relative velocity, time)
 *                 acceleration = change in velocity per second, averaged over a few loops
 *
 *   predict(t):   position + velocity·t + ½·acceleration·t²     (x, y and heading alike)
 *                 while a Choreo path runs, nudged toward where the path will be at that time
 * </pre>
 *
 * <p>To check it on the robot: every loop it also predicts {@link #CHECK_LOOKAHEAD_SECONDS} ahead,
 * and when that moment comes compares with where the robot really is. {@link #getErrorMeters()} and
 * {@link #getErrorDegrees()} are that comparison (logged under PosePredictor/ by Robot).
 *
 * <p>Plain Java with no hardware, so it can be tested with made-up motion (see the test folder).
 */
public class PosePredictor {
    /** How far ahead the self-check predicts. Also what Robot logs as "Predicted". */
    public static final double CHECK_LOOKAHEAD_SECONDS = 0.1;

    /**
     * Loops of acceleration to average: one loop's change in velocity is mostly noise. TODO: tune
     */
    private static final int ACCELERATION_SMOOTHING_LOOPS = 5;

    private Pose2d pose = new Pose2d();
    private double time;
    private double vx, vy, omega; // field-relative: m/s, m/s, rad/s
    private double ax, ay, alpha; // m/s², m/s², rad/s²
    private boolean hasUpdate = false;

    private final LinearFilter axFilter = LinearFilter.movingAverage(ACCELERATION_SMOOTHING_LOOPS);
    private final LinearFilter ayFilter = LinearFilter.movingAverage(ACCELERATION_SMOOTHING_LOOPS);
    private final LinearFilter alphaFilter =
            LinearFilter.movingAverage(ACCELERATION_SMOOTHING_LOOPS);

    /* The Choreo path being driven right now, if any */
    private Trajectory<SwerveSample> path = null;
    private double pathStartTime;
    private boolean pathMirrored;

    /* Self-check: predictions waiting for their moment to come */
    private record Check(double dueTime, Pose2d predicted) {}

    private final ArrayDeque<Check> checks = new ArrayDeque<>();
    private double errorMeters = 0;
    private double errorDegrees = 0;

    /**
     * Call once per loop with the newest measurement.
     *
     * @param pose where the robot is
     * @param fieldVelocity how fast it's moving, FIELD-relative (not robot-relative)
     * @param timeSeconds when that was measured (any clock, as long as it's always the same one)
     */
    public void update(Pose2d pose, ChassisVelocities fieldVelocity, double timeSeconds) {
        if (hasUpdate) {
            final double dt = timeSeconds - time;
            if (dt <= 0) {
                return; // nothing new
            }
            ax = axFilter.calculate((fieldVelocity.vx - vx) / dt);
            ay = ayFilter.calculate((fieldVelocity.vy - vy) / dt);
            alpha = alphaFilter.calculate((fieldVelocity.omega - omega) / dt);
        }
        this.pose = pose;
        this.time = timeSeconds;
        vx = fieldVelocity.vx;
        vy = fieldVelocity.vy;
        omega = fieldVelocity.omega;
        hasUpdate = true;

        // Self-check: grade the predictions whose moment has come, then make a new one
        while (!checks.isEmpty() && checks.peek().dueTime() <= timeSeconds) {
            final Pose2d predicted = checks.poll().predicted();
            errorMeters = predicted.getTranslation().getDistance(pose.getTranslation());
            errorDegrees = Math.abs(predicted.getRotation().minus(pose.getRotation()).getDegrees());
        }
        checks.add(
                new Check(timeSeconds + CHECK_LOOKAHEAD_SECONDS, predict(CHECK_LOOKAHEAD_SECONDS)));
    }

    /**
     * Where the robot will be {@code seconds} from the last update.
     *
     * <p>While a Choreo path runs, the physics guess is nudged toward where the path says the robot
     * will be: strongly when they nearly agree, hardly at all when they don't (the robot has been
     * knocked off the path, and the path no longer means much).
     */
    public Pose2d predict(double seconds) {
        final Pose2d physics =
                new Pose2d(
                        pose.getX() + vx * seconds + 0.5 * ax * seconds * seconds,
                        pose.getY() + vy * seconds + 0.5 * ay * seconds * seconds,
                        pose.getRotation()
                                .plus(
                                        Rotation2d.fromRadians(
                                                omega * seconds
                                                        + 0.5 * alpha * seconds * seconds)));

        if (path == null) {
            return physics;
        }
        final var sample = path.sampleAt(time - pathStartTime + seconds, pathMirrored);
        if (sample.isEmpty()) {
            return physics;
        }
        final Pose2d planned = sample.get().getPose();
        final Translation2d toPlan = planned.getTranslation().minus(physics.getTranslation());
        final double turnToPlan = planned.getRotation().minus(physics.getRotation()).getRadians();
        return new Pose2d(
                physics.getTranslation().plus(toPlan.times(Math.exp(-toPlan.getNorm()))),
                physics.getRotation()
                        .plus(
                                Rotation2d.fromRadians(
                                        turnToPlan * Math.exp(-Math.abs(turnToPlan)))));
    }

    /** How fast the robot will be moving (field-relative) {@code seconds} from the last update */
    public ChassisVelocities predictVelocity(double seconds) {
        return new ChassisVelocities(vx + ax * seconds, vy + ay * seconds, omega + alpha * seconds);
    }

    /**
     * Tells the predictor a Choreo path started or stopped. Robot hands this to the AutoFactory as
     * its trajectory logger, so it's called by itself.
     *
     * @param path the path as drawn (blue side), or null when it stopped
     * @param mirrored true on the red alliance (the path is being driven mirrored)
     * @param timeSeconds now, on the same clock as {@link #update}
     */
    public void setPath(Trajectory<SwerveSample> path, boolean mirrored, double timeSeconds) {
        this.path = path;
        this.pathMirrored = mirrored;
        this.pathStartTime = timeSeconds;
    }

    /** How far off the last graded prediction was, in meters (see the class comment) */
    public double getErrorMeters() {
        return errorMeters;
    }

    /** How far off the last graded prediction's heading was, in degrees */
    public double getErrorDegrees() {
        return errorDegrees;
    }
}
