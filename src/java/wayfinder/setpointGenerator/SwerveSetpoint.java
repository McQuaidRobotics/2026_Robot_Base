package wayfinder.setpointGenerator;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;
import monologue.ProceduralStructGenerator;
import monologue.ProceduralStructGenerator.FixedSizeArray;
import wpilibExt.Speeds.FieldSpeeds;
import wpilibExt.Speeds.RobotSpeeds;

public record SwerveSetpoint(
        RobotSpeeds speeds,
        @FixedSizeArray(size = 4) AdvancedSwerveModuleState[] moduleStates,
        Rotation2d heading)
        implements StructSerializable {
    public static SwerveSetpoint zeroed() {
        return new SwerveSetpoint(
                RobotSpeeds.kZero,
                new AdvancedSwerveModuleState[] {
                    new AdvancedSwerveModuleState(0, Rotation2d.kZero, 0),
                    new AdvancedSwerveModuleState(0, Rotation2d.kZero, 0),
                    new AdvancedSwerveModuleState(0, Rotation2d.kZero, 0),
                    new AdvancedSwerveModuleState(0, Rotation2d.kZero, 0)
                },
                Rotation2d.kZero);
    }

    public final FieldSpeeds fieldSpeeds() {
        return speeds.asFieldRelative(heading);
    }

    public static final Struct<SwerveSetpoint> struct =
            ProceduralStructGenerator.genRecord(SwerveSetpoint.class);
}
