package igknighters.commands.teleop;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Translation2d;
import igknighters.Robot;
import igknighters.controllers.DriverController;
import igknighters.subsystems.swerve.Swerve;
import igknighters.util.log.Log;

public class TeleopSwerveJoystickHeadingCmd extends TeleopSwerveJoystickRepulsor {

    private final double heading;
    private final SwerveRequest.FieldCentric m_driveRequest =
            new SwerveRequest.FieldCentric()
                    .withDeadband(
                            Robot.consts
                                            .swerve()
                                            .getCommonSwerveConsts()
                                            .getMaxSpeedMetersPerSecond()
                                    * 0.1)
                    .withRotationalDeadband(RotationsPerSecond.of(0.75).in(RadiansPerSecond) * .1)
                    .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
                    .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo);
    private final PIDController rotationController;

    public TeleopSwerveJoystickHeadingCmd(
            Swerve swerve,
            DriverController controller,
            double heading,
            double kP,
            double kI,
            double kD) {
        super(swerve, controller);
        rotationController = new PIDController(kP, kI, kD);
        this.heading = heading;
        rotationController.enableContinuousInput(-180, 180);
        addRequirements(swerve);
    }

    @Override
    public void execute() {
        double omega =
                rotationController.calculate(
                        swerve.getState().Pose.getRotation().getDegrees(), heading);
        if (!Robot.consts.disableAllLogs()) {
            Log.log(
                    "ROBOT/Commands/Swerve/TeleopSwerveHeadingCmd/Swerve Heading: ",
                    (swerve.getState().Pose.getRotation().getDegrees()));
            Log.log(
                    "ROBOT/Commands/Swerve/TeleopSwerveHeadingCmd/error: ",
                    (swerve.getState().Pose.getRotation().getDegrees() - heading));
            Log.log("ROBOT/Commands/Swerve/TeleopSwerveHeadingCmd/PID CALCULATION: ", omega);
        }
        Translation2d vt = translationStick();

        double allianceFlipper = 1.0;
        // if (AllianceSymmetry.isBlue()) {
        //     allianceFlipper = 1.0;
        // } else {
        //     allianceFlipper = -1.0;
        // }

        swerve.setControl(
                m_driveRequest
                        .withVelocityX(
                                vt.getX()
                                        * Robot.consts
                                                .swerve()
                                                .getCommonSwerveConsts()
                                                .getMaxSpeedMetersPerSecond()
                                        * allianceFlipper)
                        .withVelocityY(
                                vt.getY()
                                        * Robot.consts
                                                .swerve()
                                                .getCommonSwerveConsts()
                                                .getMaxSpeedMetersPerSecond()
                                        * allianceFlipper)
                        .withRotationalRate(omega));
    }
}
