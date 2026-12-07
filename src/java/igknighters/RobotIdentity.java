package igknighters;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import igknighters.generated.DemoBotTunerConstants;
import igknighters.generated.FirstBotTunerConstants;
import igknighters.generated.SecondBotTunerConstants;
import igknighters.subsystems.drivetrain.CommandSwerveDrivetrain;
import java.util.function.Supplier;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.util.Alert;

/**
 * Which robot this code is running on, told apart by the controller's serial number, so one program
 * runs on every robot (as in 2026). Each robot has its own Tuner X constants in {@code generated/};
 * everything else in the code is shared.
 *
 * <p>An unknown serial number (a new or swapped controller) runs as the first bot and raises a high
 * alert saying so, rather than refusing to start. TODO: the serial numbers below are the 2026
 * roboRIOs'. Put in each SystemCore's: it's printed at startup and logged as "RobotSerial" in the
 * log's metadata.
 */
public enum RobotIdentity {
    FIRST_BOT(
            "032B4B20",
            FirstBotTunerConstants::createDrivetrain,
            FirstBotTunerConstants.kSpeedAt12Volts,
            FirstBotTunerConstants.FrontLeft,
            FirstBotTunerConstants.FrontRight,
            FirstBotTunerConstants.BackLeft,
            FirstBotTunerConstants.BackRight),
    SECOND_BOT(
            "03260ABB",
            SecondBotTunerConstants::createDrivetrain,
            SecondBotTunerConstants.kSpeedAt12Volts,
            SecondBotTunerConstants.FrontLeft,
            SecondBotTunerConstants.FrontRight,
            SecondBotTunerConstants.BackLeft,
            SecondBotTunerConstants.BackRight),
    DEMO_BOT(
            "TBD",
            DemoBotTunerConstants::createDrivetrain,
            DemoBotTunerConstants.kSpeedAt12Volts,
            DemoBotTunerConstants.FrontLeft,
            DemoBotTunerConstants.FrontRight,
            DemoBotTunerConstants.BackLeft,
            DemoBotTunerConstants.BackRight);

    /** The controller's serial number on this robot */
    public final String serialNumber;

    /** Builds this robot's swerve drive. Call once (Robot does). */
    public final Supplier<CommandSwerveDrivetrain> createDrivetrain;

    /** This robot's top speed */
    public final LinearVelocity speedAt12Volts;

    /** This robot's four modules (front left, front right, back left, back right) */
    public final SwerveModuleConstants<?, ?, ?>[] modules;

    RobotIdentity(
            String serialNumber,
            Supplier<CommandSwerveDrivetrain> createDrivetrain,
            LinearVelocity speedAt12Volts,
            SwerveModuleConstants<?, ?, ?>... modules) {
        this.serialNumber = serialNumber;
        this.createDrivetrain = createDrivetrain;
        this.speedAt12Volts = speedAt12Volts;
        this.modules = modules;
    }

    private static RobotIdentity current = null;

    /** Which robot this is. Worked out once, the first time it's asked. */
    public static RobotIdentity get() {
        if (current == null) {
            final String serial = RobotController.getSerialNumber();
            current = FIRST_BOT;
            boolean known = false;
            for (final RobotIdentity robot : values()) {
                if (robot.serialNumber.equals(serial)) {
                    current = robot;
                    known = true;
                }
            }
            RobotLog.event("Robot serial number " + serial + ": running as " + current);
            // In the simulator there's no real serial number, and the first bot is the right guess
            if (!known && RobotBase.isReal()) {
                new Alert(
                                "Robot",
                                "Unknown serial number "
                                        + serial
                                        + ": running as FIRST_BOT (RobotIdentity)",
                                Alert.Level.HIGH)
                        .set(true);
            }
        }
        return current;
    }
}
