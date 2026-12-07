package igknighters.subsystems.drivetrain;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import igknighters.RobotIdentity;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.RobotController;

/**
 * The drivetrain when the swerve is turned off ({@code Constants.HARDWARE}): no motors, no CAN
 * traffic, and nothing that can move. For running the whole robot code on a robot (or a bench) with
 * only the mechanisms being prototyped plugged in.
 *
 * <p>What it reports back, so the rest of the code keeps working:
 *
 * <ul>
 *   <li>Field-relative velocity requests (what {@code DriveCommands.driveTo} sends) are driven
 *       perfectly, so drive-to-a-spot steps arrive. Other driving (sticks, SysId) is ignored: the
 *       robot stands still.
 *   <li>Choreo paths are driven perfectly: the pose jumps to each sample, so autos run through
 *       every step on time, including anything waiting for the robot to reach a spot.
 *   <li>{@code resetPose} sets the pose. Vision measurements are ignored.
 * </ul>
 */
public class NoDrivetrain implements Drivetrain {
    private final SwerveDriveState state = new SwerveDriveState(4);
    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(
                    java.util.Arrays.stream(RobotIdentity.get().modules)
                            .map(m -> new Translation2d(m.LocationX, m.LocationY))
                            .toArray(Translation2d[]::new));

    /** Same as the real drivetrain: the "idle while disabled" and "hold still" commands need it */
    @Override
    public boolean controllableDuringDisabled() {
        return true;
    }

    /** WPILib's clock: it follows the simulator's time, and needs no CTRE device to run */
    private static double now() {
        return RobotController.getTime() / 1e6;
    }

    @Override
    public SwerveDriveState getState() {
        state.Timestamp = now(); // time moves on, even if the robot doesn't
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

    private double lastControlTime = now();

    @Override
    public void setControl(SwerveRequest request) {
        final double now = now();
        final double dt = Math.min(now - lastControlTime, 0.1); // capped: no leap after a pause
        lastControlTime = now;
        if (request instanceof SwerveRequest.ApplyFieldVelocity field) {
            final var v = field.Velocity;
            state.Pose =
                    new Pose2d(
                            state.Pose.getX() + v.vx * dt,
                            state.Pose.getY() + v.vy * dt,
                            state.Pose.getRotation().plus(Rotation2d.fromRadians(v.omega * dt)));
        }
    }

    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

    @Override
    public void registerTelemetry(Consumer<SwerveDriveState> telemetryFunction) {}

    @Override
    public Command applyRequest(String name, Supplier<SwerveRequest> request) {
        return runRepeatedly(() -> setControl(request.get())).named(name);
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
