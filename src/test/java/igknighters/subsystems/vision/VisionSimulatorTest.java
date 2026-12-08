package igknighters.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import igknighters.subsystems.drivetrain.Drivetrain.TimedPose;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class VisionSimulatorTest {
    /** Never drops a frame, never adds noise: what's seen is exactly the truth */
    private static final Random NO_LUCK =
            new Random() {
                @Override
                public double nextDouble() {
                    return 0.5;
                }

                @Override
                public double nextGaussian() {
                    return 0;
                }
            };

    private static final VisionSimulator.Camera FRONT = new VisionSimulator.Camera(0, 60, 5);
    private static final VisionSimulator.Camera BACK = new VisionSimulator.Camera(180, 60, 5);

    private static VisionSimulator robotAt(Pose2d pose, Translation2d... tags) {
        return new VisionSimulator(List.of(tags), () -> new TimedPose(pose, 1.5), NO_LUCK);
    }

    @Test
    void seesATagInFrontAndReportsTheTruth() {
        final var robot = new Pose2d(2, 4, Rotation2d.ZERO);
        final var seen = robotAt(robot, new Translation2d(5, 4)).estimate(FRONT);
        assertTrue(seen.isPresent());
        assertEquals(robot, seen.get().pose());
        assertEquals(1.5, seen.get().timestamp()); // the time that pose was true, passed through
        assertEquals(3, seen.get().nearestTagMeters(), 1e-9);
        assertTrue(robotAt(robot, new Translation2d(5, 4)).estimate(BACK).isEmpty());
    }

    @Test
    void wrapsAroundBehindTheRobot() {
        // Facing 170°, a tag at -170° from the robot is 20° off center: in a 60° view.
        // (2026 compared raw angles, so a camera's view past 180° saw nothing.)
        final var robot = new Pose2d(0, 0, Rotation2d.fromDegrees(170));
        final var tag = new Translation2d(3, Rotation2d.fromDegrees(-170));
        assertTrue(robotAt(robot, tag).estimate(FRONT).isPresent());

        // And a camera looking backward at 180° + 170° sees a tag at -10°
        final var behind = new Translation2d(3, Rotation2d.fromDegrees(-10));
        assertTrue(robotAt(robot, behind).estimate(BACK).isPresent());
    }

    @Test
    void tooFarOrOutsideTheViewIsNotSeen() {
        final var robot = new Pose2d(0, 0, Rotation2d.ZERO);
        assertTrue(robotAt(robot, new Translation2d(6, 0)).estimate(FRONT).isEmpty()); // past 5 m
        assertTrue(robotAt(robot, new Translation2d(0, 3)).estimate(FRONT).isEmpty()); // 90° off
    }

    @Test
    void loadsThe2026Layout() {
        assertEquals(32, VisionSimulator.loadTags("apriltags/2026-rebuilt.json").size());
    }
}
