package igknighters.opmodes.utility;

import igknighters.Robot;
import igknighters.subsystems.CommandSwerveDrivetrain;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

/**
 * Drivetrain SysId characterization. Select this in the Driver Station's Utility mode.
 *
 * <p>Hold back (view)/start (menu) and X/Y to run the routines. Each routine should be run exactly
 * once in a single log. Which routine runs (translation, steer or rotation) is selected in {@link
 * CommandSwerveDrivetrain}.
 *
 * <p>In the original Commands v2 example these bindings lived in teleop. With opmodes they get
 * their own utility opmode, so they can't be triggered by accident while driving.
 */
@Utility(name = "SysId Drivetrain")
public class SysIdUtility implements OpMode {
    public SysIdUtility(Robot robot) {
        final CommandSwerveDrivetrain drivetrain = robot.drivetrain;
        final CommandXboxController controller = robot.controller;

        controller.view().and(controller.y()).whileTrue(drivetrain.sysIdDynamic(Direction.FORWARD));
        controller.view().and(controller.x()).whileTrue(drivetrain.sysIdDynamic(Direction.REVERSE));
        controller
                .menu()
                .and(controller.y())
                .whileTrue(drivetrain.sysIdQuasistatic(Direction.FORWARD));
        controller
                .menu()
                .and(controller.x())
                .whileTrue(drivetrain.sysIdQuasistatic(Direction.REVERSE));
    }
}
