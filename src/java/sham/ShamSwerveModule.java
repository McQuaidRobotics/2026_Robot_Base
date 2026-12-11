package sham;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.epilogue.logging.EpilogueBackend;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.MomentOfInertia;
import java.util.function.Supplier;
import sham.ShamArena.ShamEnvTiming;
import sham.ShamMechanism.MechanismDynamics;
import sham.ShamMechanism.MechanismState;
import sham.ShamMechanism.MechanismVariables;
import sham.configs.ShamSwerveConfig;
import sham.configs.ShamSwerveModuleConfig;
import sham.utils.RuntimeLog;
import wpilibExt.MeasureMath;
import wpilibExt.MeasureMath.XY;
import wpilibExt.Velocity2d;

public class ShamSwerveModule {
    private final ShamRobot<ShamSwerve> robot;
    private final ShamMechanism driveMech;
    private final ShamMechanism steerMech;
    private final double wheelsCoefficientOfFriction;
    private final Force gravityForce;
    private final Distance wheelRadius;
    private final Translation2d translation;
    private final int moduleId;
    protected final EpilogueBackend logger;

    private final ShamEnvTiming timing;

    ShamSwerveModule(
            ShamRobot<ShamSwerve> robot,
            ShamSwerveConfig config,
            EpilogueBackend logger,
            int moduleId,
            Force gravityForce,
            Supplier<MomentOfInertia> rotorInertia,
            ShamMotorController driveController,
            ShamMotorController steerController) {
        this.logger = logger.getNested("SwerveModule" + moduleId);
        this.robot = robot;
        final ShamSwerveModuleConfig moduleConfig = config.swerveModuleConfig;
        timing = robot.timing();
        this.gravityForce = gravityForce;
        translation = config.moduleTranslations[moduleId];
        driveMech =
                new ShamMechanism(
                        "SwerveModuleDriveMotor" + moduleId,
                        moduleConfig.driveConfig.motor,
                        driveController,
                        moduleConfig.driveConfig.rotorInertia,
                        moduleConfig.driveConfig.gearRatio,
                        moduleConfig.driveConfig.friction,
                        new MechanismDynamics() {
                            @Override
                            public MomentOfInertia extraInertia() {
                                return rotorInertia.get();
                            }
                        },
                        moduleConfig.driveConfig.limits,
                        moduleConfig.driveConfig.noise,
                        timing);
        steerMech =
                new ShamMechanism(
                        "SwerveModuleSteerMotor" + moduleId,
                        moduleConfig.steerConfig.motor,
                        steerController,
                        moduleConfig.steerConfig.rotorInertia,
                        moduleConfig.steerConfig.gearRatio,
                        moduleConfig.steerConfig.friction,
                        MechanismDynamics.zero(),
                        moduleConfig.steerConfig.limits,
                        moduleConfig.steerConfig.noise,
                        timing);
        robot.addMechanism(driveMech);
        robot.addMechanism(steerMech);
        wheelsCoefficientOfFriction = config.swerveModuleConfig.tireCoefficientOfFriction;
        wheelRadius = Meters.of(config.swerveModuleConfig.wheelsRadiusMeters);
        this.moduleId = moduleId;

        RuntimeLog.debug("Created a swerve module simulation");
    }

    public record ModuleMotorPair<T>(T drive, T steer) {}

    public ModuleMotorPair<MechanismVariables> inputs() {
        return new ModuleMotorPair<>(driveMech.variables(), steerMech.variables());
    }

    public ModuleMotorPair<MechanismState> outputs() {
        return new ModuleMotorPair<>(driveMech.state(), steerMech.state());
    }

    public SwerveModuleState state() {
        return new SwerveModuleState(
                driveMech.state().velocity().in(RadiansPerSecond) * wheelRadius.in(Meters),
                new Rotation2d(steerMech.state().position()));
    }

    protected void teardown() {
        robot.removeMechanism(driveMech);
        robot.removeMechanism(steerMech);
    }

    protected Translation2d translation() {
        return translation;
    }

    protected int id() {
        return moduleId;
    }

    protected XY<Force> force(final Rotation2d robotHeading) {
        final Rotation2d steerMechAngle =
                new Rotation2d(steerMech.state().position()).plus(robotHeading);
        logger.log("worldAngle", steerMechAngle, Rotation2d.struct);
        final Force gripForce = gravityForce.times(wheelsCoefficientOfFriction);
        final Force driveMechAppliedForce = driveMech.variables().torque().div(wheelRadius);

        final boolean isSkidding = MeasureMath.abs(driveMechAppliedForce).gt(gripForce);
        final Force propellingForce;
        if (isSkidding) {
            propellingForce = gripForce.times(MeasureMath.signum(driveMechAppliedForce));
        } else {
            propellingForce = driveMechAppliedForce;
        }

        logger.log("isSkidding", isSkidding);
        logger.log("propellingForce", propellingForce);

        return XY.of(propellingForce, steerMechAngle);
    }

    protected XY<Force> friction(ChassisVelocities chassisSpeeds, Rotation2d robotHeading) {
        final Force gripForce = gravityForce.times(wheelsCoefficientOfFriction);

        final Distance drivebaseRadius = Meters.of(translation.getNorm());
        final LinearVelocity tangentialVelocity =
                MetersPerSecond.of(
                        chassisSpeeds.omega * drivebaseRadius.in(Meters));
        final Rotation2d tangentialAngle =
                translation.getAngle().rotateBy(robotHeading).rotateBy(Rotation2d.kCCW_90deg);
        final Velocity2d tangentialVelocityVector =
                new Velocity2d(
                        tangentialVelocity.times(tangentialAngle.getCos()),
                        tangentialVelocity.times(tangentialAngle.getSin()));
        final Velocity2d moduleWorldVelocity =
                new Velocity2d(chassisSpeeds.vx, chassisSpeeds.vy);
        final Velocity2d moduleDriveVelocity =
                new Velocity2d(
                        driveMech.state().velocity().in(RadiansPerSecond) * wheelRadius.in(Meters),
                        new Rotation2d(steerMech.state().position()).plus(robotHeading));
        final Velocity2d unwantedVelocity =
                moduleWorldVelocity.plus(tangentialVelocityVector).minus(moduleDriveVelocity);

        logger.log("tangentialVelocity", tangentialVelocity);
        logger.log("tangentialVelocityVector", tangentialVelocityVector, Velocity2d.struct);
        logger.log("moduleWorldVelocity", moduleWorldVelocity, Velocity2d.struct);
        logger.log("moduleDriveVelocity", moduleDriveVelocity, Velocity2d.struct);
        logger.log("unwantedVelocity", unwantedVelocity, Velocity2d.struct);

        return new XY<Force>(
                gripForce.times(-Math.signum(unwantedVelocity.getVX())),
                gripForce.times(-Math.signum(unwantedVelocity.getVY())));
    }
}
