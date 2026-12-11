package wayfinder.setpointGenerator;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.util.struct.Struct;

public class AdvancedSwerveModuleState extends SwerveModuleState {
    public double steerVelocity;
    public double driveAcceleration;

    public AdvancedSwerveModuleState(
            double speedMetersPerSecond, Rotation2d angle, double driveMetersPerSec2) {
        super(speedMetersPerSecond, angle);
        this.driveAcceleration = driveMetersPerSec2;
    }

    // todo: implement custom struct
    public static final Struct<SwerveModuleState> struct = SwerveModuleState.struct;

    public static AdvancedSwerveModuleState fromBase(SwerveModuleState base) {
        return new AdvancedSwerveModuleState(base.velocity, base.angle, 0.0);
    }
}
