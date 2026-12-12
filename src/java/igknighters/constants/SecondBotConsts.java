package igknighters.constants;

import igknighters.subsystems.swerve.swerveconstants.CommonSwerveConsts;
import igknighters.subsystems.swerve.swerveconstants.SwerveConsts;

public class SecondBotConsts extends RobotConsts {

    public static final boolean disableAllLogs = true;

    @Override
    public SWERVE_CONSTS swerve() {
        return new SwerveConstsProvider();
    }

    public static class SwerveConstsProvider implements SWERVE_CONSTS {
        static SwerveConsts swerveConsts = new SwerveConsts();
        static CommonSwerveConsts commonSwerveConsts = swerveConsts.getSwerveConsts();

        @Override
        public CommonSwerveConsts getCommonSwerveConsts() {
            return commonSwerveConsts;
        }
    }

    @Override
    public boolean disableAllLogs() {
        return disableAllLogs;
    }

    @Override
    public kLEDConsts LED() {
        return new SecondBotLEDConsts() {};
    }

    @Override
    public kLimelightVisionConsts limelightVision() {
        return new SecondBotLimelightVisionConsts();
    }

    public static class SecondBotLEDConsts implements kLEDConsts {
        @Override
        public int length() {
            return 90;
        }

        @Override
        public BufferViewConfig[] bufferViewConstants() {
            BufferViewConfig[] array = {new BufferViewConfig("67", 0, length() - 1, false)};
            return array;
        }
    }

    public static class SecondBotLimelightVisionConsts implements kLimelightVisionConsts {
        @Override
        public String primaryCam() {
            return "limelight";
        }

        @Override
        public String frontCam() {
            return "limelight-intake";
        }

        @Override
        public String backCam() {
            return "limelight-back";
        }

        @Override
        public String rightCam() {
            return "limelight-left";
        }

        @Override
        public boolean disableVisionLogs() {
            return true;
        }
    }
}
