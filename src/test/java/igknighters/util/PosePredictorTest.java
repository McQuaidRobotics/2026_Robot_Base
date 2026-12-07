package igknighters.util;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Made-up motion, fed to the predictor one 20 ms loop at a time */
class PosePredictorTest {
    private static final double LOOP = 0.02;

    /** Drives with x(t), y(t), heading(t) known exactly, for 1 s; returns the predictor */
    private static PosePredictor drive(double vx0, double ax, double heading0, double omega) {
        final var predictor = new PosePredictor();
        for (int i = 0; i <= 50; i++) {
            final double t = i * LOOP;
            predictor.update(
                    new Pose2d(
                            vx0 * t + 0.5 * ax * t * t,
                            0,
                            Rotation2d.fromRadians(heading0 + omega * t)),
                    new ChassisVelocities(vx0 + ax * t, 0, omega),
                    t);
        }
        return predictor; // last update at t = 1 s
    }

    @Test
    void constantSpeedAndTurn() {
        final Pose2d predicted = drive(2.0, 0, 0, 1.0).predict(0.5);
        assertEquals(2.0 * 1.5, predicted.getX(), 1e-6); // x = v·t
        assertEquals(1.5, predicted.getRotation().getRadians(), 1e-6); // turns the way it's turning
    }

    @Test
    void accelerationCounts() {
        // 2026's "1 / 2 * a * t²" was integer division, so this term was always zero
        final Pose2d predicted = drive(0, 2.0, 0, 0).predict(0.5);
        assertEquals(0.5 * 2.0 * 1.5 * 1.5, predicted.getX(), 1e-3);
        assertEquals(2.0 * 1.5, drive(0, 2.0, 0, 0).predictVelocity(0.5).vx, 1e-3);
    }

    @Test
    void headingWrapsAroundPi() {
        // Turning left through 180°: 170° + 20° is -170°, not 190° (or 2026's -550°)
        final double start = Math.toRadians(170) - 1.0 * Math.toRadians(20); // at 170° when t = 1 s
        final Pose2d predicted = drive(0, 0, start, Math.toRadians(20)).predict(1.0);
        assertEquals(-170, predicted.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void choreoPathPullsTowardThePath() {
        // Robot standing still at x = 0; the path says it will be at x = 0.5 one second from now
        final double[] none = new double[4];
        final var path =
                new Trajectory<SwerveSample>(
                        "Test",
                        List.of(
                                // 0.5 m/s the whole way (Choreo interpolates using the speeds)
                                new SwerveSample(0, 0.0, 0, 0, 0.5, 0, 0, 0, 0, 0, none, none),
                                new SwerveSample(2, 1.0, 0, 0, 0.5, 0, 0, 0, 0, 0, none, none)),
                        List.of(),
                        List.of());
        final var predictor = drive(0, 0, 0, 0);
        predictor.setPath(path, false, 1.0); // path started at t = 1 s, the last update

        final double x = predictor.predict(1.0).getX();
        assertTrue(x > 0 && x < 0.5, "should move part way toward the path's 0.5, got " + x);

        predictor.setPath(null, false, 1.0);
        assertEquals(0, predictor.predict(1.0).getX(), 1e-9); // path over: physics only
    }

    @Test
    void selfCheckGradesPredictions() {
        // Perfectly steady motion is perfectly predictable
        final var predictor = drive(1.5, 0, 0, 0.5);
        assertEquals(0, predictor.getErrorMeters(), 1e-6);
        assertEquals(0, predictor.getErrorDegrees(), 1e-6);
    }
}
