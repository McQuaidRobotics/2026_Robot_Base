package igknighters.subsystems.swerve.swerveconstants;

import org.wpilib.command2.Subsystem;
import igknighters.subsystems.swerve.CommandSwerveDrivetrain;

public abstract class CommonSwerveConsts {
    public abstract CommandSwerveDrivetrain createDrivetrain(Subsystem requirement);

    public abstract double getMaxSpeedMetersPerSecond();
}
