package igknighters.opmodes.auto;

import igknighters.Robot;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/**
 * An autonomous opmode that does nothing. Always keep one: it's the safe choice when the robot is
 * broken, or an alliance partner needs you out of the way.
 *
 * <p>This is also the smallest possible opmode: a class in {@code igknighters.opmodes} with an
 * annotation and a constructor that takes the Robot. With nothing set up, the drivetrain falls back
 * to idling and no state machine runs, so every mechanism stays where it is.
 */
@Autonomous(name = "Do Nothing")
public class DoNothingAuto implements OpMode {
    public DoNothingAuto(Robot robot) {}
}
