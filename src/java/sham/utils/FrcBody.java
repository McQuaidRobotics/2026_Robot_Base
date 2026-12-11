package sham.utils;

import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;
import monologue.ProceduralStructGenerator;
import org.dyn4j.dynamics.Body;
import sham.utils.mathutils.GeometryConvertor;
import wpilibExt.Velocity2d;

public class FrcBody extends Body {
    public record FrcBodySnapshot(
            Pose2d pose,
            Mass mass,
            MomentOfInertia momentOfInertia,
            Velocity2d velocity,
            AngularVelocity angularVelocity,
            double linearDamping,
            double angularDamping,
            double gravityScale,
            boolean isBullet,
            double atRestTime,
            Translation2d forces,
            Torque torque,
            Translation2d accumulatedForce,
            Torque accumulatedTorque)
            implements StructSerializable {
        public static final Struct<FrcBodySnapshot> struct =
                ProceduralStructGenerator.genRecord(FrcBodySnapshot.class);
    }

    public FrcBodySnapshot snapshot() {
        return new FrcBodySnapshot(
                GeometryConvertor.toWpilibPose2d(getTransform()),
                GeometryConvertor.toWpilibUnit(getMass()).getFirst(),
                GeometryConvertor.toWpilibUnit(getMass()).getSecond(),
                new Velocity2d(getLinearVelocity().x, getLinearVelocity().y),
                RadiansPerSecond.of(getAngularVelocity()),
                getLinearDamping(),
                getAngularDamping(),
                getGravityScale(),
                isBullet(),
                this.atRestTime,
                new Translation2d(getForce().x, getForce().y),
                NewtonMeters.of(getTorque()),
                new Translation2d(getAccumulatedForce().x, getAccumulatedForce().y),
                NewtonMeters.of(getAccumulatedTorque()));
    }
}
