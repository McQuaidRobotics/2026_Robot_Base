package sham.shamController.unitSafeControl;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radian;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Second;

import org.wpilib.epilogue.logging.EpilogueBackend;
import org.wpilib.math.util.Pair;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularAccelerationUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearAccelerationUnit;
import org.wpilib.units.LinearVelocityUnit;
import org.wpilib.units.Measure;
import org.wpilib.units.PerUnit;
import org.wpilib.units.Unit;
import org.wpilib.units.VelocityUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Per;

public class UnitFeedback {
    /** A PD controller that uses units to ensure that the controller is used correctly. */
    public static class PIDFeedback<O extends Unit, Q extends Unit> {
        private final org.wpilib.math.controller.PIDController internalController;
        private final O outputUnit;
        private final Q inputUnit;

        public PIDFeedback(Per<O, Q> kP, Per<O, Q> kI, Per<O, VelocityUnit<Q>> kD) {
            outputUnit = kP.unit().numerator();
            inputUnit = kP.unit().denominator();
            internalController =
                    new org.wpilib.math.controller.PIDController(
                            kP.baseUnitMagnitude(), kI.baseUnitMagnitude(), kD.baseUnitMagnitude());
        }

        public static <O extends Unit> LinearPIDFeedback<O> forLinear(
                O outputUnit, double kP, double kD) {
            return new LinearPIDFeedback<O>(
                    PerUnit.combine(outputUnit, Meters).ofNative(kP),
                    PerUnit.combine(outputUnit, Meters).ofNative(0.0),
                    PerUnit.combine(outputUnit, Meters.per(Second)).ofNative(kD));
        }

        public static <O extends Unit> AngularPIDFeedback<O> forAngular(
                O outputUnit, double kP, double kD) {
            return new AngularPIDFeedback<O>(
                    PerUnit.combine(outputUnit, Radians).ofNative(kP),
                    PerUnit.combine(outputUnit, Radians).ofNative(0.0),
                    PerUnit.combine(outputUnit, Radians.per(Second)).ofNative(kD));
        }

        public static <O extends Unit> LinearVelocityPIDFeedback<O> forLinearVelocity(
                O outputUnit, double kP) {
            return new LinearVelocityPIDFeedback<O>(
                    PerUnit.combine(outputUnit, MetersPerSecond).ofNative(kP),
                    PerUnit.combine(outputUnit, MetersPerSecond).ofNative(0.0),
                    PerUnit.combine(outputUnit, MetersPerSecond.per(Second)).ofNative(0.0));
        }

        public static <O extends Unit> AngularVelocityPIDFeedback<O> forAngularVelocity(
                O outputUnit, double kP) {
            return new AngularVelocityPIDFeedback<O>(
                    PerUnit.combine(outputUnit, RadiansPerSecond).ofNative(kP),
                    PerUnit.combine(outputUnit, RadiansPerSecond).ofNative(0.0),
                    PerUnit.combine(outputUnit, RadiansPerSecond.per(Second)).ofNative(0.0));
        }

        public void logGains(EpilogueBackend logger) {
            logger.log("kP", internalController.getP());
            logger.log("kI", internalController.getI());
            logger.log("kD", internalController.getD());
            logger.log("outputUnit", outputUnit.name());
            logger.log("inputUnit", inputUnit.name());
        }

        @SuppressWarnings("unchecked")
        public Pair<Measure<O>, Measure<Q>> calculate(Measure<Q> measurement, Measure<Q> setpoint) {
            var o =
                    (Measure<O>)
                            outputUnit.of(
                                    internalController.calculate(
                                            measurement.baseUnitMagnitude(),
                                            setpoint.baseUnitMagnitude()));
            var error = (Measure<Q>) inputUnit.of(internalController.getError());
            return new Pair<>(o, error);
        }

        public PIDFeedback<O, Q> withTolerance(Measure<Q> tolerance) {
            internalController.setTolerance(tolerance.baseUnitMagnitude());
            return this;
        }

        public PIDFeedback<O, Q> withTolerance(
                Measure<Q> positionTolerance, Measure<Q> velocityTolerance) {
            internalController.setTolerance(
                    positionTolerance.baseUnitMagnitude(), velocityTolerance.baseUnitMagnitude());
            return this;
        }

        public PIDFeedback<O, Q> withContinuousInput(
                Measure<Q> minimumInput, Measure<Q> maximumInput) {
            internalController.enableContinuousInput(
                    minimumInput.baseUnitMagnitude(), maximumInput.baseUnitMagnitude());
            return this;
        }

        public O getOutputUnit() {
            return outputUnit;
        }

        public Q getInputUnit() {
            return inputUnit;
        }
    }

    public static class LinearPIDFeedback<O extends Unit> extends PIDFeedback<O, DistanceUnit> {

        public LinearPIDFeedback(
                Per<O, DistanceUnit> kP, Per<O, DistanceUnit> kI, Per<O, LinearVelocityUnit> kD) {
            super(
                    kP,
                    kI,
                    PerUnit.combine(kD.unit().numerator(), VelocityUnit.combine(Meters, Second))
                            .ofNative(kD.baseUnitMagnitude()));
        }

        public Pair<Measure<O>, Measure<DistanceUnit>> calculate(
                Distance measurement, Distance setpoint) {
            return super.calculate(measurement, setpoint);
        }
    }

    public static class LinearVelocityPIDFeedback<O extends Unit>
            extends PIDFeedback<O, LinearVelocityUnit> {
        public LinearVelocityPIDFeedback(
                Per<O, LinearVelocityUnit> kP,
                Per<O, LinearVelocityUnit> kI,
                Per<O, LinearAccelerationUnit> kD) {
            super(
                    kP,
                    kI,
                    PerUnit.combine(
                                    kD.unit().numerator(),
                                    VelocityUnit.combine(MetersPerSecond, Second))
                            .ofNative(kD.baseUnitMagnitude()));
        }

        public Pair<Measure<O>, Measure<LinearVelocityUnit>> calculate(
                LinearVelocity measurement, LinearVelocity setpoint) {
            return super.calculate(measurement, setpoint);
        }
    }

    public static class AngularPIDFeedback<O extends Unit> extends PIDFeedback<O, AngleUnit> {

        public AngularPIDFeedback(
                Per<O, AngleUnit> kP, Per<O, AngleUnit> kI, Per<O, AngularVelocityUnit> kD) {
            super(
                    kP,
                    kI,
                    PerUnit.combine(kD.unit().numerator(), VelocityUnit.combine(Radian, Second))
                            .ofNative(kD.baseUnitMagnitude()));
        }

        public Pair<Measure<O>, Measure<AngleUnit>> calculate(Angle measurement, Angle setpoint) {
            return super.calculate(measurement, setpoint);
        }

        public AngularPIDFeedback<O> withContinuousAngularInput() {
            super.withContinuousInput(Radian.of(-Math.PI), Radian.of(Math.PI));
            return this;
        }
    }

    public static class AngularVelocityPIDFeedback<O extends Unit>
            extends PIDFeedback<O, AngularVelocityUnit> {
        public AngularVelocityPIDFeedback(
                Per<O, AngularVelocityUnit> kP,
                Per<O, AngularVelocityUnit> kI,
                Per<O, AngularAccelerationUnit> kD) {
            super(
                    kP,
                    kI,
                    PerUnit.combine(
                                    kD.unit().numerator(),
                                    VelocityUnit.combine(RadiansPerSecond, Second))
                            .ofNative(kD.baseUnitMagnitude()));
        }

        public Pair<Measure<O>, Measure<AngularVelocityUnit>> calculate(
                AngularVelocity measurement, AngularVelocity setpoint) {
            return super.calculate(measurement, setpoint);
        }
    }
}
