package igknighters;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.TelemetryTable;

/**
 * LOGGING for the drivetrain. The drivetrain calls {@link #telemeterize} every time its odometry
 * updates (Robot.java hooks it up with {@code drivetrain.registerTelemetry}).
 *
 * <p>The drive and steer motors' own signals are in the .hoot file already. This logs what the
 * drivetrain as a whole believes:
 *
 * <pre>
 *   Drive/Pose              where the robot thinks it is (wheels + gyro + Limelights)
 *   Drive/MeasuredSpeeds    how fast it's really moving, from the wheel encoders
 *   Drive/CommandedSpeeds   how fast the code asked it to move
 *   Drive/Field             the same pose, as a field widget for the dashboard
 *   Drive/OdometryPeriod (s), Drive/FailedDaqs     health of the odometry thread
 * </pre>
 *
 * Commanded vs measured speed is how to spot a drivetrain that isn't doing what it's told.
 */
public class SwerveTelemetry {
    private final TelemetryTable table = RobotLog.table("Drive");
    private final Field2d field = new Field2d();
    private final SwerveDriveKinematics kinematics;

    /**
     * @param kinematics the drivetrain's kinematics ({@code drivetrain.getKinematics()}), to turn
     *     the four modules' targets back into one "commanded speed" for the robot
     */
    public SwerveTelemetry(SwerveDriveKinematics kinematics) {
        this.kinematics = kinematics;
    }

    /** Accepts the swerve drive state and logs it. */
    public void telemeterize(SwerveDriveState state) {
        /* The whole state goes into the hoot log, time-aligned with the motor signals */
        SignalLogger.writeStruct("DriveState", state.getStruct(), state, state.Timestamp);

        /* The values people read */
        table.log("Pose", state.Pose, Pose2d.struct);
        table.log("MeasuredSpeeds", state.Velocity, ChassisVelocities.struct);
        table.log(
                "CommandedSpeeds",
                kinematics.toChassisVelocities(state.ModuleTargets),
                ChassisVelocities.struct);

        table.log("OdometryPeriod (s)", state.OdometryPeriod);
        table.log("FailedDaqs", state.FailedDaqs);

        /* For the dashboard's field view */
        field.setRobotPose(state.Pose);
        table.log("Field", field);

        /*
         * TODO (season): to see each module in AdvantageScope's swerve view, also log
         *   table.log("ModuleStates", state.ModuleVelocities, SwerveModuleVelocity.struct);
         *   table.log("ModuleTargets", state.ModuleTargets, SwerveModuleVelocity.struct);
         */
    }
}
