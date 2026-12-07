package igknighters.subsystems.drivetrain;

import choreo.util.ChoreoAllianceFlipUtil;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import igknighters.RobotLog;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Ready-made drivetrain commands and checks, for opmodes and autos. Ported from 2026's
 * SwerveCommands and heading-lock teleop commands.
 *
 * <h2>Poses are field poses</h2>
 *
 * Every pose here is a plain field pose (origin at the blue alliance's right corner). For a pose
 * written for the blue side that should mirror on red, wrap it: {@link #forAlliance(Pose2d)}. That
 * uses Choreo's flipping, so it always mirrors the same way as the Choreo paths.
 */
public final class DriveCommands {
    private DriveCommands() {}

    /* TODO: tune on carpet. Start slow; an auto that arrives is worth more than a fast one. */
    private static final double DEFAULT_MAX_SPEED = 2.5; // m/s
    private static final double DEFAULT_MAX_TURN_RATE = Math.PI; // rad/s
    private static final double ARRIVED_METERS = 0.05;
    private static final double ARRIVED_RADIANS = Math.toRadians(3);

    /**
     * Heading-lock gains, in (rad/s) per radian of error. TODO: tune (SysId's rotation routine).
     */
    private static final double HEADING_KP = 7.0;

    private static final double HEADING_KD = 0.0;

    /** A blue-side pose, mirrored when we're on red (the same way Choreo mirrors its paths) */
    public static Pose2d forAlliance(Pose2d bluePose) {
        return ChoreoAllianceFlipUtil.shouldFlip()
                ? ChoreoAllianceFlipUtil.flip(bluePose)
                : bluePose;
    }

    /**
     * Drives straight to a pose and ends when the robot is there (within 5 cm and 3°). Three PID
     * loops (x, y, heading), field-relative from the blue side, so it works on either alliance.
     * Give it a timeout wherever something could be in the way.
     *
     * <p>Fixed from 2026's moveToSimple: that drove from the driver's point of view with negated
     * speeds (right on one alliance only), had its heading wrap set backwards, and never ended.
     *
     * @param target worked out when the command starts (the alliance isn't known any earlier), so
     *     {@code () -> forAlliance(SPOT)} works
     */
    public static Command driveTo(
            Drivetrain drivetrain,
            String name,
            Supplier<Pose2d> target,
            double maxSpeed,
            double maxTurnRate) {
        final var request =
                new SwerveRequest.ApplyFieldVelocity()
                        .withDriveRequestType(DriveRequestType.Velocity);
        final var x = new PIDController(4.0, 0, 0);
        final var y = new PIDController(4.0, 0, 0);
        final var heading = new PIDController(5.0, 0, 0);
        heading.enableContinuousInput(-Math.PI, Math.PI);
        final var table = RobotLog.table("DriveTo");

        return drivetrain
                .run(
                        coroutine -> {
                            final Pose2d goal = target.get();
                            x.reset();
                            y.reset();
                            heading.reset();
                            RobotLog.event("DriveTo: " + name);

                            final BooleanSupplier arrived =
                                    isAt(drivetrain, goal, ARRIVED_METERS, ARRIVED_RADIANS);
                            while (!arrived.getAsBoolean()) {
                                final Pose2d pose = drivetrain.getState().Pose;
                                table.log("Target", goal, Pose2d.struct);
                                table.log(
                                        "Distance (m)",
                                        pose.getTranslation().getDistance(goal.getTranslation()));
                                drivetrain.setControl(
                                        request.withVelocity(
                                                new ChassisVelocities(
                                                        clamp(
                                                                x.calculate(
                                                                        pose.getX(), goal.getX()),
                                                                maxSpeed),
                                                        clamp(
                                                                y.calculate(
                                                                        pose.getY(), goal.getY()),
                                                                maxSpeed),
                                                        clamp(
                                                                heading.calculate(
                                                                        pose.getRotation()
                                                                                .getRadians(),
                                                                        goal.getRotation()
                                                                                .getRadians()),
                                                                maxTurnRate))));
                                coroutine.yield();
                            }
                            drivetrain.setControl(request.withVelocity(new ChassisVelocities()));
                            RobotLog.event("DriveTo: arrived at " + name);
                        })
                .named("DriveTo." + name);
    }

    /** {@link #driveTo(Drivetrain, String, Supplier, double, double)} at the default speeds */
    public static Command driveTo(Drivetrain drivetrain, String name, Supplier<Pose2d> target) {
        return driveTo(drivetrain, name, target, DEFAULT_MAX_SPEED, DEFAULT_MAX_TURN_RATE);
    }

    /**
     * Drives with the given speeds while the robot keeps facing a heading: heading lock. Both are
     * from the driver's point of view (like stick driving), so 0° is "away from the driver". Never
     * ends.
     *
     * @param velocity m/s, x away from the driver, y to the driver's left
     * @param heading which way to face, read every loop (a fixed angle, or where a stick points)
     */
    public static Command driveFacing(
            Drivetrain drivetrain,
            String name,
            Supplier<Translation2d> velocity,
            Supplier<Rotation2d> heading) {
        final var facing =
                new SwerveRequest.FieldCentricFacingAngle()
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                        .withSteerRequestType(SteerRequestType.MotionMagicExpo);
        facing.HeadingController.setPID(HEADING_KP, 0, HEADING_KD); // CTRE starts these at 0
        final var straight =
                new SwerveRequest.FieldCentric()
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                        .withSteerRequestType(SteerRequestType.MotionMagicExpo);
        return drivetrain.applyRequest(
                "Drivetrain." + name,
                () -> {
                    final Translation2d v = velocity.get();
                    final Rotation2d target = heading.get();
                    if (target == null) { // nothing to face: drive without turning
                        return straight.withVelocityX(v.getX())
                                .withVelocityY(v.getY())
                                .withRotationalRate(0);
                    }
                    return facing.withVelocityX(v.getX())
                            .withVelocityY(v.getY())
                            .withTargetDirection(target);
                });
    }

    /** Stops the wheels, once. (Holding still is already what happens when nothing drives.) */
    public static Command stop(Drivetrain drivetrain) {
        final var stop = new SwerveRequest.ApplyRobotVelocity();
        return drivetrain.run(coroutine -> drivetrain.setControl(stop)).named("Drivetrain.Stop");
    }

    /**
     * Tells the drivetrain the robot faces straight away from our driver station right now (2026's
     * zeroGyro): sets the pose's heading, keeping its position. Unlike the menu button's "reset
     * forward", this changes the pose itself, so autos and vision see it too.
     */
    public static Command resetHeading(Drivetrain drivetrain) {
        return Command.noRequirements(
                        coroutine -> {
                            final var forward = forAlliance(new Pose2d()).getRotation();
                            drivetrain.resetPose(
                                    new Pose2d(
                                            drivetrain.getState().Pose.getTranslation(), forward));
                        })
                .named("Drivetrain.ResetHeading");
    }

    /** True while the robot is within the tolerances of a pose. Heading wraps (179° ≈ -179°). */
    public static BooleanSupplier isAt(
            Drivetrain drivetrain, Pose2d target, double toleranceMeters, double toleranceRadians) {
        return () -> {
            final Pose2d pose = drivetrain.getState().Pose;
            return pose.getTranslation().getDistance(target.getTranslation()) <= toleranceMeters
                    && Math.abs(target.getRotation().minus(pose.getRotation()).getRadians())
                            <= toleranceRadians;
        };
    }

    /**
     * True while the robot moves at a field-relative velocity, within a tolerance on each part.
     * 2026's isAtVelocityAndNotAtStart is {@code () -> isAtVelocity(...) && !isAt(start, ...)}.
     */
    public static BooleanSupplier isAtVelocity(
            Drivetrain drivetrain, ChassisVelocities target, ChassisVelocities tolerance) {
        return () -> {
            final var state = drivetrain.getState();
            final Translation2d field =
                    new Translation2d(state.Velocity.vx, state.Velocity.vy)
                            .rotateBy(state.Pose.getRotation());
            return Math.abs(field.getX() - target.vx) <= tolerance.vx
                    && Math.abs(field.getY() - target.vy) <= tolerance.vy
                    && Math.abs(state.Velocity.omega - target.omega) <= tolerance.omega;
        };
    }

    private static double clamp(double value, double max) {
        return Math.max(-max, Math.min(max, value));
    }
}
