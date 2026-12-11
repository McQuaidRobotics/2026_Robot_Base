package igknighters.subsystems.drivetrain;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * What the rest of the code may ask of the drivetrain. Two versions:
 *
 * <ul>
 *   <li>{@link CommandSwerveDrivetrain}: the real swerve drive (and the simulated one).
 *   <li>{@link NoDrivetrain}: for running the robot code with the swerve unplugged, while the
 *       mechanisms are prototyped. Turned on in {@code Constants.HARDWARE}.
 * </ul>
 *
 * Code outside these two uses this type, so it works with either.
 */
public interface Drivetrain extends Mechanism {
    SwerveDriveState getState();

    SwerveDriveKinematics getKinematics();

    void resetPose(Pose2d pose);

    /** A pose and the time it was true, on the drivetrain's clock: always read together */
    record TimedPose(Pose2d pose, double timestamp) {}

    /**
     * SIMULATOR ONLY: where the robot really is, as opposed to where it thinks it is
     * (getState().Pose, which vision can pull around), and when. For the vision simulator.
     */
    default TimedPose simulatedTruePose() {
        final var state = getState(); // the stand-in drives perfectly, so it's the same
        return new TimedPose(state.Pose, state.Timestamp);
    }

    /** Drives toward one sample of a Choreo path (Choreo calls this every loop of a path) */
    void followTrajectory(SwerveSample sample);

    void addVisionMeasurement(
            Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> stdDevs);

    void registerTelemetry(Consumer<SwerveDriveState> telemetryFunction);

    /** Applies a swerve request once (call it every loop to keep driving) */
    void setControl(SwerveRequest request);

    /** A command that applies a swerve request every loop until it's canceled */
    Command applyRequest(String name, Supplier<SwerveRequest> request);

    /** Makes the way the robot is facing now "forward" for field-centric driving */
    Command seedFieldCentricCommand();

    Command sysIdQuasistatic(SysIdRoutine.Direction direction);

    Command sysIdDynamic(SysIdRoutine.Direction direction);
}
