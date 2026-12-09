package igknighters;

import com.ctre.phoenix6.SignalLogger;
import igknighters.subsystems.drivetrain.Drivetrain;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

/**
 * LOGGING for the drivetrain. The drive and steer motors' own signals are in the .hoot file
 * already. This logs what the drivetrain as a whole believes:
 *
 * <pre>
 *   Drive/Pose              where the robot thinks it is (wheels + gyro + Limelights)
 *   Drive/MeasuredSpeeds    how fast it's really moving, from the wheel encoders
 *   Drive/CommandedSpeeds   how fast the code asked it to move
 *   Drive/ModuleStates, Drive/ModuleTargets       for AdvantageScope's swerve view
 *   Drive/OdometryPeriod (s), Drive/FailedDaqs     health of the odometry thread
 * </pre>
 *
 * Commanded vs measured speed is how to spot a drivetrain that isn't doing what it's told.
 *
 * <p>Two places, because of threads: CTRE hands over every odometry update (250 times a second) on
 * its own thread, which goes straight into the hoot file. AdvantageKit may only be called from the
 * main loop, so the outputs above are logged once per loop from the latest state.
 */
public class SwerveTelemetry {
    private final RobotLog.Table table = RobotLog.table("Drive");
    private final Field2d field = RobotLog.field2d();
    private final Drivetrain drivetrain;

    public SwerveTelemetry(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        Telemetry.log("FIELD", field);

        // Odometry thread: the whole state into the hoot log, time-aligned with the motor signals
        drivetrain.registerTelemetry(
                state ->
                        SignalLogger.writeStruct(
                                "DriveState", state.getStruct(), state, state.Timestamp));

        // Main loop: AdvantageKit
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    private void periodic() {
        final var state = drivetrain.getState();
        field.setRobotPose(state.Pose);
        table.log("Pose", state.Pose, Pose2d.struct);
        table.log("MeasuredSpeeds", state.Velocity, ChassisVelocities.struct);
        table.log(
                "CommandedSpeeds",
                drivetrain.getKinematics().toChassisVelocities(state.ModuleTargets),
                ChassisVelocities.struct);
        table.log("ModuleStates", SwerveModuleVelocity.struct, state.ModuleVelocities);
        table.log("ModuleTargets", SwerveModuleVelocity.struct, state.ModuleTargets);
        table.log("OdometryPeriod (s)", state.OdometryPeriod);
        table.log("FailedDaqs", state.FailedDaqs);
    }
}
