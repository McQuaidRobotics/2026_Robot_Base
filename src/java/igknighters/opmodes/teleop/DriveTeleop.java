package igknighters.opmodes.teleop;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import igknighters.Robot;
import igknighters.subsystems.CommandSwerveDrivetrain;
import igknighters.superstructure.Superstructure;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * The driver's controls: one Xbox controller (port 0).
 *
 * <pre>
 *   Left stick ............ drive (field-centric)
 *   Right stick (X) ....... turn
 *   Start (menu) .......... reset which way is "forward"
 *
 *   Right trigger (hold) .. intake a game piece
 *   Right bumper (hold) ... score (starts once the robot is in position)
 *
 *   View (back) button .... stop trusting the Limelights / trust them again
 * </pre>
 *
 * <h2>Rules for this file</h2>
 *
 * <ul>
 *   <li>Buttons only make <b>requests</b> ({@code superstructure.requestIntake()}). They never run
 *       a mechanism directly; the state machine decides what the robot does about it.
 *   <li>One binding per line, with a plain-words comment right above it.
 *   <li>Keep the table above in step with the bindings below.
 * </ul>
 */
@Teleop(name = "Drive")
public class DriveTeleop implements OpMode {
    /**
     * Stick shaping from 2026 (ControllerConstants): a small deadzone, then gentle near the middle
     * of the stick and full speed at the edge. Input and output are 0 to 1.
     */
    private static final InterpolatingDoubleTreeMap TRANSLATION_CURVE =
            curve(
                    0.0, 0.0,
                    0.03, 0.0, // deadzone
                    0.4, 0.3,
                    1.0, 1.0);

    private static final InterpolatingDoubleTreeMap ROTATION_CURVE =
            curve(
                    0.0, 0.0,
                    0.03, 0.0, // deadzone
                    0.5, 0.3,
                    0.7, 0.6,
                    1.0, 1.0);

    /**
     * Scales all driving speed, 0 to 1. Change it on the dashboard (Tunables › Drive › Detune), for
     * demos or a new driver. 2026's "Tunables/Detune".
     */
    private static final TunableDouble DETUNE = Tunables.addDouble("Drive/Detune", 1.0);

    private final SwerveRequest.FieldCentric drive =
            new SwerveRequest.FieldCentric()
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                    .withSteerRequestType(SteerRequestType.MotionMagicExpo);

    public DriveTeleop(Robot robot) {
        final CommandSwerveDrivetrain drivetrain = robot.drivetrain;
        final CommandXboxController controller = robot.controller;
        final Superstructure superstructure = robot.superstructure;

        /* ---- Driving ---- */

        // 2026's deadbands: ignore the slowest 10% of driving and of turning (0.75 rot/s scale)
        drive.withDeadband(robot.maxSpeed * 0.1)
                .withRotationalDeadband(RotationsPerSecond.of(0.75).in(RadiansPerSecond) * 0.1);

        // Drive with the left stick, turn with the right stick
        drivetrain.setDefaultCommand(
                drivetrain.applyRequest(
                        "Drivetrain.FieldCentricDrive",
                        () -> {
                            // X is forward and Y is left in WPILib, so the sticks are negated
                            final double x = -controller.getLeftY();
                            final double y = -controller.getLeftX();
                            final double speed =
                                    DETUNE.get() * robot.maxSpeed * shapeTranslation(x, y);
                            final double angle = Math.atan2(y, x);
                            return drive.withVelocityX(speed * Math.cos(angle))
                                    .withVelocityY(speed * Math.sin(angle))
                                    .withRotationalRate(
                                            DETUNE.get()
                                                    * robot.maxAngularRate
                                                    * shape(
                                                            ROTATION_CURVE,
                                                            -controller.getRightX()));
                        }));

        // Make the way the robot is facing now "forward"
        controller.menu().onTrue(drivetrain.seedFieldCentricCommand());

        /* ---- Superstructure ---- */

        // The state machine runs the whole time teleop is enabled, and starts from IDLE
        RobotModeTriggers.teleop().whileTrue(superstructure.createStateMachine());

        // Hold to pick up a game piece
        controller.rightTrigger().whileTrue(superstructure.requestIntake());

        // Hold to score; the robot scores as soon as it's in position
        controller.rightBumper().whileTrue(superstructure.requestScore());

        /* ---- Vision ---- */

        // Press to stop trusting the Limelights; press again to trust them
        controller.view().toggleOnTrue(robot.vision.ignore());

        /*
         * TODO (season): more buttons go here, each one a request on the superstructure.
         * A second controller: add it to Robot.java (and its port to Constants), then bind its
         * buttons here the same way.
         */
    }

    /**
     * How far the left stick is pushed, 0 to 1, shaped by the curve. A stick pushed diagonally
     * reads a little more than 1 at the corner, so (as in 2026) the diagonal is trimmed by up to
     * 0.12 before the curve, which keeps the robot from going faster diagonally.
     */
    static double shapeTranslation(double x, double y) {
        final double ax = Math.abs(x);
        final double ay = Math.abs(y);
        final double max = Math.max(ax, ay);
        if (max == 0) {
            return 0;
        }
        final double diagonal = 1.0 - Math.abs(ax - ay) / max; // 0 along an axis, 1 at 45°
        final double magnitude = Math.min(1.0, Math.max(0.0, Math.hypot(x, y) - 0.12 * diagonal));
        return TRANSLATION_CURVE.get(magnitude);
    }

    /** The curve applied to a -1 to 1 stick value, keeping its sign */
    static double shape(InterpolatingDoubleTreeMap curve, double value) {
        return Math.copySign(curve.get(Math.min(1.0, Math.abs(value))), value);
    }

    private static InterpolatingDoubleTreeMap curve(double... inOut) {
        final var map = new InterpolatingDoubleTreeMap();
        for (int i = 0; i < inOut.length; i += 2) {
            map.put(inOut[i], inOut[i + 1]);
        }
        return map;
    }
}
