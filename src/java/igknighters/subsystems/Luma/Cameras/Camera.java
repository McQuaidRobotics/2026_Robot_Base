package igknighters.subsystems.Luma.Cameras;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public abstract class Camera {
    public abstract void periodic();

    public abstract void simulationPeriodic();

    public abstract String getName();

    public abstract Translation2d getGamePieceOffset();

    public abstract Pose2d getRobotPose();

    public abstract List<Translation2d> getTargetTranslations();
}
