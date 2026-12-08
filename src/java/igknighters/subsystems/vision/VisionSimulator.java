package igknighters.subsystems.vision;

import com.google.gson.Gson;
import igknighters.subsystems.drivetrain.Drivetrain.TimedPose;
import java.io.FileReader;
import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

/**
 * Pretend Limelights, for the simulator only (LimelightLib has no simulation). Ported from 2026's
 * VisionSimulator.
 *
 * <p>Each pretend camera looks out from the robot at an angle. When a tag is inside its field of
 * view and range, it reports where the robot TRULY is, plus noise that grows with the distance to
 * the nearest tag, and now and then drops a frame. Vision then treats that like a real camera's
 * estimate: same filters, same logging, same LED status.
 *
 * <p>Fixed from 2026: the truth was the robot's own pose estimate, so vision could only add noise,
 * never correct drift (now it's the drivetrain's wheels-and-gyro-only pose, which in the simulator
 * is exact); and camera angles above 180° could never see anything.
 */
public class VisionSimulator {
    /**
     * One pretend camera.
     *
     * @param facingDegrees which way it looks: 0 = forward, 90 = left, 180 = backward
     * @param fovDegrees how wide it sees, side to side
     * @param rangeMeters tags farther than this aren't seen
     */
    public record Camera(double facingDegrees, double fovDegrees, double rangeMeters) {}

    /** What a pretend camera saw */
    public record Estimate(
            Pose2d pose,
            double timestamp,
            int tagCount,
            double nearestTagMeters,
            double stdDevMeters) {}

    /* Noise. TODO: match to the real cameras by comparing a real log's Vision/<camera>/Pose. */
    private static final double NOISE_AT_1M_METERS = 0.005; // about 8 cm at 4 m
    private static final double DROPPED_FRAME_CHANCE = 0.1;

    private final List<Translation2d> tags;
    private final Supplier<TimedPose> truePose;
    private final Random random;

    /**
     * @param tags where the AprilTags are on the field
     * @param truePose where the robot really is (see Drivetrain.simulatedTruePose)
     * @param random for the noise; a seeded one gives repeatable runs
     */
    public VisionSimulator(List<Translation2d> tags, Supplier<TimedPose> truePose, Random random) {
        this.tags = tags;
        this.truePose = truePose;
        this.random = random;
    }

    /** What this camera sees this frame: nothing if no tag is in view, or the frame was dropped */
    public Optional<Estimate> estimate(Camera camera) {
        final TimedPose truth = truePose.get();
        final Pose2d robot = truth.pose();
        final Rotation2d facing =
                robot.getRotation().plus(Rotation2d.fromDegrees(camera.facingDegrees()));

        int seen = 0;
        double nearest = Double.MAX_VALUE;
        for (final Translation2d tag : tags) {
            final Translation2d toTag = tag.minus(robot.getTranslation());
            final double distance = toTag.getNorm();
            // Angle between where the camera looks and the tag; Rotation2d wraps it to ±180°
            final double offCenter =
                    Math.abs(toTag.getAngle().orElse(facing).minus(facing).getDegrees());
            if (distance <= camera.rangeMeters() && offCenter <= camera.fovDegrees() / 2) {
                seen++;
                nearest = Math.min(nearest, distance);
            }
        }
        if (seen == 0 || random.nextDouble() < DROPPED_FRAME_CHANCE) {
            return Optional.empty();
        }

        final double stdDev = NOISE_AT_1M_METERS * Math.max(1.0, nearest * nearest);
        final Pose2d noisy =
                new Pose2d(
                        robot.getX() + random.nextGaussian() * stdDev,
                        robot.getY() + random.nextGaussian() * stdDev,
                        robot.getRotation()); // heading isn't taken from cameras anyway
        return Optional.of(new Estimate(noisy, truth.timestamp(), seen, nearest, stdDev));
    }

    /* The parts of a WPILib AprilTag layout JSON that are needed (Gson skips local classes) */
    private record Xyz(double x, double y, double z) {}

    private record TagPose(Xyz translation) {}

    private record Tag(int ID, TagPose pose) {}

    private record Layout(List<Tag> tags) {}

    /**
     * Reads tag positions from a WPILib AprilTag layout JSON in the deploy folder (e.g.
     * "apriltags/2026-rebuilt.json"). 2027 WPILib doesn't ship the layouts yet.
     */
    public static List<Translation2d> loadTags(String deployPath) {
        final Path file = Filesystem.getDeployDirectory().toPath().resolve(deployPath);
        try (var reader = new FileReader(file.toFile())) {
            final List<Translation2d> tags = new ArrayList<>();
            for (final Tag tag : new Gson().fromJson(reader, Layout.class).tags()) {
                tags.add(
                        new Translation2d(
                                tag.pose().translation().x(), tag.pose().translation().y()));
            }
            return tags;
        } catch (IOException e) {
            throw new IllegalStateException("Couldn't read the AprilTag layout " + file, e);
        }
    }
}
