package igknighters.subsystems.drivetrain;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import igknighters.generated.TunerConstants;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * The drivetrain when the swerve is turned off ({@code Constants.HARDWARE}): no motors, no CAN
 * traffic, and nothing that can move. For running the whole robot code on a robot (or a bench) with
 * only the mechanisms being prototyped plugged in.
 *
 * <p>What it reports back, so the rest of the code keeps working:
 *
 * <ul>
 *   <li>Driving requests (sticks, SysId) are ignored: the robot "stands still".
 *   <li>Choreo paths are driven perfectly: the pose jumps to each sample, so autos run through
 *       every step on time, including anything waiting for the robot to reach a spot.
 *   <li>{@code resetPose} sets the pose. Vision measurements are ignored.
 * </ul>
 */
public class NoDrivetrain implements Drivetrain {
    private final SwerveDriveState state = new SwerveDriveState(4);
    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(
                    new Translation2d(
                            TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
                    new Translation2d(
                            TunerConstants.FrontRight.LocationX,
                            TunerConstants.FrontRight.LocationY),
                    new Translation2d(
                            TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
                    new Translation2d(
                            TunerConstants.BackRight.LocationX,
                            TunerConstants.BackRight.LocationY));

    /** Same as the real drivetrain: the "idle while disabled" and "hold still" commands need it */
    @Override
    public boolean controllableDuringDisabled() {
        return true;
    }

    @Override
    public SwerveDriveState getState() {
        state.Timestamp = Utils.getCurrentTimeSeconds(); // time moves on, even if the robot doesn't
        return state;
    }

    @Override
    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    @Override
    public void resetPose(Pose2d pose) {
        state.Pose = pose;
    }

    @Override
    public void followTrajectory(SwerveSample sample) {
        state.Pose = sample.getPose();
    }

    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

    @Override
    public void registerTelemetry(Consumer<SwerveDriveState> telemetryFunction) {}

    @Override
    public Command applyRequest(String name, Supplier<SwerveRequest> request) {
        return runRepeatedly(() -> {}).named(name);
    }

    @Override
    public Command seedFieldCentricCommand() {
        return Command.noRequirements(coroutine -> {}).named("Drivetrain.SeedFieldCentric");
    }

    @Override
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return Command.noRequirements(coroutine -> {}).named("Drivetrain.SysId (no drivetrain)");
    }

    @Override
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdQuasistatic(direction);
    }
}
