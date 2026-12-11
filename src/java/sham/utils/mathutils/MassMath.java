package sham.utils.mathutils;

import static wpilibExt.MeasureMath.*;

import org.wpilib.math.util.Pair;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;
import wpilibExt.MeasureMath;

public class MassMath {
    public record PhysicsMass(Mass mass, MomentOfInertia moi) {
        public LinearAcceleration accelerationDueToForce(Force force) {
            return force.div(mass);
        }

        public AngularAcceleration accelerationDueToTorque(Torque torque) {
            return div(torque, moi);
        }

        public Pair<XY<LinearAcceleration>, AngularAcceleration> accelerationsDueToForce(
                XY<Force> forces, XY<Distance> forcePosition) {
            final LinearAcceleration xAccel = accelerationDueToForce(forces.x());
            final LinearAcceleration yAccel = accelerationDueToForce(forces.y());
            final AngularAcceleration omegaAccel =
                    accelerationDueToTorque(
                            forcePosition.cross(forces, Torque.class, MeasureMath::times));
            return new Pair<>(new XY<>(xAccel, yAccel), omegaAccel);
        }

        public Force forceDueToAcceleration(LinearAcceleration acceleration) {
            return times(acceleration, mass);
        }

        public Torque torqueDueToAcceleration(AngularAcceleration acceleration) {
            return times(acceleration, moi);
        }

        public Pair<XY<Force>, Torque> forcesDueToAcceleration(
                XY<LinearAcceleration> acceleration, XY<Distance> forcePosition) {
            final Force xForce = forceDueToAcceleration(acceleration.x());
            final Force yForce = forceDueToAcceleration(acceleration.y());
            final Torque omegaForce =
                    times(forcePosition.x(), yForce).minus(times(forcePosition.y(), xForce));
            return new Pair<>(new XY<>(xForce, yForce), omegaForce);
        }

        public Pair<XY<Force>, Torque> forcesDueToOffsetForces(
                XY<Force> forces, XY<Distance> forcePosition) {
            final Force xForce = forces.x();
            final Force yForce = forces.y();
            final Torque omegaForce = forcePosition.cross(forces, Torque.class, MeasureMath::times);
            return new Pair<>(new XY<>(xForce, yForce), omegaForce);
        }
    }
}
