package sham.shamController.unitSafeControl;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radian;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.epilogue.logging.EpilogueBackend;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularAccelerationUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.Measure;
import org.wpilib.units.PerUnit;
import org.wpilib.units.Unit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Per;
import org.wpilib.units.measure.Time;

public sealed interface UnitFeedforward<O extends Unit> {
    public void logGains(EpilogueBackend logger);

    public Measure<O> calculate(AngularVelocity goalRate, AngularAcceleration goalRateRate);

    public Measure<O> calculate(AngularVelocity goalRate, AngularVelocity nextGoalRate);

    public Measure<O> calculate(AngularVelocity goalRate);

    public default Measure<O> calculate(
            Angle position, AngularVelocity goalRate, AngularAcceleration goalRateRate) {
        return calculate(goalRate, goalRateRate);
    }

    public default Measure<O> calculate(
            Angle position, AngularVelocity goalRate, AngularVelocity nextGoalRate) {
        return calculate(goalRate, nextGoalRate);
    }

    public default Measure<O> calculate(Angle position, AngularVelocity goalRate) {
        return calculate(goalRate);
    }

    public Measure<O> calculateStatics(Angle position, double sign);

    public static final class SimpleFeedforward<O extends Unit> implements UnitFeedforward<O> {
        private final org.wpilib.math.controller.SimpleMotorFeedforward internalFeedforward;
        private final O outputUnit;
        final Measure<O> kS;
        final Per<O, AngularVelocityUnit> kV;
        final Per<O, AngularAccelerationUnit> kA;

        public SimpleFeedforward(
                Measure<O> kS,
                Per<O, AngularVelocityUnit> kV,
                Per<O, AngularAccelerationUnit> kA,
                Time dt) {
            outputUnit = kS.baseUnit();
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
            internalFeedforward =
                    new org.wpilib.math.controller.SimpleMotorFeedforward(
                            kS.baseUnitMagnitude(),
                            kV.in(PerUnit.combine(outputUnit, RadiansPerSecond)),
                            kA.in(PerUnit.combine(outputUnit, RadiansPerSecondPerSecond)),
                            dt.in(Seconds));
        }

        public static SimpleFeedforward<VoltageUnit> forVoltage(
                AngleUnit inputUnit, double kS, double kV, double kA, Time dt) {
            return new SimpleFeedforward<VoltageUnit>(
                    Volts.of(kS),
                    Volts.per(inputUnit.per(Seconds)).ofNative(kV),
                    Volts.per(inputUnit.per(Seconds).per(Seconds)).ofNative(kA),
                    dt);
        }

        public static SimpleFeedforward<CurrentUnit> forCurrent(
                AngleUnit inputUnit, double kS, double kV, double kA, Time dt) {
            return new SimpleFeedforward<CurrentUnit>(
                    Amps.of(kS),
                    Amps.per(inputUnit.per(Seconds)).ofNative(kV),
                    Amps.per(inputUnit.per(Seconds).per(Seconds)).ofNative(kA),
                    dt);
        }

        @Override
        public void logGains(EpilogueBackend logger) {
            logger.log("kS", kS.baseUnitMagnitude());
            logger.log("kV", kV.baseUnitMagnitude());
            logger.log("kA", kA.baseUnitMagnitude());
            logger.log("outputUnit", outputUnit.name());
            logger.log("inputUnit", Radian.name());
            logger.log("feedforwardType", "Flywheel");
        }

        @SuppressWarnings({"unchecked", "removal"})
        @Override
        public Measure<O> calculate(AngularVelocity goalRate, AngularAcceleration goalRateRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculate(
                                    goalRate.in(RadiansPerSecond),
                                    goalRateRate.in(RadiansPerSecondPerSecond)));
        }

        @SuppressWarnings("unchecked")
        @Override
        public Measure<O> calculate(AngularVelocity goalRate, AngularVelocity nextGoalRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculateWithVelocities(
                                    goalRate.in(RadiansPerSecond),
                                    nextGoalRate.in(RadiansPerSecond)));
        }

        @SuppressWarnings({"unchecked"})
        @Override
        public Measure<O> calculate(AngularVelocity goalRate) {
            return (Measure<O>)
                    outputUnit.of(internalFeedforward.calculate(goalRate.in(RadiansPerSecond)));
        }

        @Override
        public Measure<O> calculateStatics(Angle position, double sign) {
            return kS.times(sign);
        }
    }

    public static final class ElevatorFeedforward<O extends Unit> implements UnitFeedforward<O> {
        private final org.wpilib.math.controller.ElevatorFeedforward internalFeedforward;
        private final O outputUnit;
        final Measure<O> kS, kG;
        final Per<O, AngularVelocityUnit> kV;
        final Per<O, AngularAccelerationUnit> kA;

        public ElevatorFeedforward(
                Measure<O> kS,
                Measure<O> kG,
                Per<O, AngularVelocityUnit> kV,
                Per<O, AngularAccelerationUnit> kA,
                Time dt) {
            outputUnit = kS.baseUnit();
            internalFeedforward =
                    new org.wpilib.math.controller.ElevatorFeedforward(
                            kS.baseUnitMagnitude(),
                            kG.baseUnitMagnitude(),
                            kV.in(PerUnit.combine(outputUnit, RadiansPerSecond)),
                            kA.in(PerUnit.combine(outputUnit, RadiansPerSecondPerSecond)),
                            dt.in(Seconds));
            this.kS = kS;
            this.kG = kG;
            this.kV = kV;
            this.kA = kA;
        }

        public static ElevatorFeedforward<VoltageUnit> forVoltage(
                AngleUnit inputUnit, double kS, double kG, double kV, double kA, Time dt) {
            return new ElevatorFeedforward<VoltageUnit>(
                    Volts.of(kS),
                    Volts.of(kG),
                    Volts.per(inputUnit.per(Seconds)).ofNative(kV),
                    Volts.per(inputUnit.per(Seconds).per(Seconds)).ofNative(kA),
                    dt);
        }

        public static ElevatorFeedforward<CurrentUnit> forCurrent(
                AngleUnit inputUnit, double kS, double kG, double kV, double kA, Time dt) {
            return new ElevatorFeedforward<CurrentUnit>(
                    Amps.of(kS),
                    Amps.of(kG),
                    Amps.per(inputUnit.per(Seconds)).ofNative(kV),
                    Amps.per(inputUnit.per(Seconds).per(Seconds)).ofNative(kA),
                    dt);
        }

        @Override
        public void logGains(EpilogueBackend logger) {
            logger.log("kS", kS);
            logger.log("kG", kG);
            logger.log("kV", kV);
            logger.log("kA", kA);
            logger.log("outputUnit", outputUnit.name());
            logger.log("inputUnit", Meters.name());
            logger.log("feedforwardType", "Elevator");
        }

        @SuppressWarnings({"unchecked", "removal"})
        @Override
        public Measure<O> calculate(AngularVelocity goalRate, AngularAcceleration goalRateRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculate(
                                    goalRate.in(RadiansPerSecond),
                                    goalRateRate.in(RadiansPerSecondPerSecond)));
        }

        @SuppressWarnings("unchecked")
        @Override
        public Measure<O> calculate(AngularVelocity goalRate, AngularVelocity nextGoalRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculateWithVelocities(
                                    goalRate.in(RadiansPerSecond),
                                    nextGoalRate.in(RadiansPerSecond)));
        }

        @SuppressWarnings({"unchecked"})
        @Override
        public Measure<O> calculate(AngularVelocity goalRate) {
            return (Measure<O>)
                    outputUnit.of(internalFeedforward.calculate(goalRate.in(RadiansPerSecond)));
        }

        @Override
        public Measure<O> calculateStatics(Angle position, double sign) {
            return kS.times(sign).plus(kG);
        }
    }

    public static final class ArmFeedforward<O extends Unit> implements UnitFeedforward<O> {
        private final org.wpilib.math.controller.ArmFeedforward internalFeedforward;
        private final O outputUnit;
        final Measure<O> kS, kG;
        final Per<O, AngularVelocityUnit> kV;
        final Per<O, AngularAccelerationUnit> kA;

        public ArmFeedforward(
                Measure<O> kS,
                Measure<O> kG,
                Per<O, AngularVelocityUnit> kV,
                Per<O, AngularAccelerationUnit> kA,
                Time dt) {
            outputUnit = kS.baseUnit();
            internalFeedforward =
                    new org.wpilib.math.controller.ArmFeedforward(
                            kS.baseUnitMagnitude(),
                            kG.baseUnitMagnitude(),
                            kV.in(PerUnit.combine(outputUnit, RadiansPerSecond)),
                            kA.in(PerUnit.combine(outputUnit, RadiansPerSecondPerSecond)),
                            dt.in(Seconds));
            this.kS = kS;
            this.kG = kG;
            this.kV = kV;
            this.kA = kA;
        }

        public static ArmFeedforward<VoltageUnit> forVoltage(
                AngleUnit inputUnit, double kS, double kG, double kV, double kA, Time dt) {
            return new ArmFeedforward<VoltageUnit>(
                    Volts.of(kS),
                    Volts.of(kG),
                    Volts.per(inputUnit.per(Seconds)).ofNative(kV),
                    Volts.per(inputUnit.per(Seconds).per(Seconds)).ofNative(kA),
                    dt);
        }

        public static ArmFeedforward<CurrentUnit> forCurrent(
                AngleUnit inputUnit, double kS, double kG, double kV, double kA, Time dt) {
            return new ArmFeedforward<CurrentUnit>(
                    Amps.of(kS),
                    Amps.of(kG),
                    Amps.per(inputUnit.per(Seconds)).ofNative(kV),
                    Amps.per(inputUnit.per(Seconds).per(Seconds)).ofNative(kA),
                    dt);
        }

        @Override
        public void logGains(EpilogueBackend logger) {
            logger.log("kS", kS);
            logger.log("kG", kG);
            logger.log("kV", kV);
            logger.log("kA", kA);
            logger.log("outputUnit", outputUnit.name());
            logger.log("inputUnit", Radian.name());
            logger.log("feedforwardType", "Arm");
        }

        @Override
        public Measure<O> calculate(AngularVelocity goalRate) {
            throw new UnsupportedOperationException();
        }

        @Override
        public Measure<O> calculate(AngularVelocity goalRate, AngularVelocity nextGoalRate) {
            throw new UnsupportedOperationException();
        }

        @Override
        public Measure<O> calculate(AngularVelocity goalRate, AngularAcceleration goalRateRate) {
            throw new UnsupportedOperationException();
        }

        @Override
        @SuppressWarnings({"unchecked", "removal"})
        public Measure<O> calculate(
                Angle currentAngle, AngularVelocity goalRate, AngularAcceleration goalRateRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculate(
                                    currentAngle.in(Radian),
                                    goalRate.in(RadiansPerSecond),
                                    goalRateRate.in(RadiansPerSecondPerSecond)));
        }

        @Override
        @SuppressWarnings("unchecked")
        public Measure<O> calculate(
                Angle currentAngle, AngularVelocity goalRate, AngularVelocity nextGoalRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculateWithVelocities(
                                    currentAngle.in(Radian),
                                    goalRate.in(RadiansPerSecond),
                                    nextGoalRate.in(RadiansPerSecond)));
        }

        @Override
        @SuppressWarnings({"unchecked"})
        public Measure<O> calculate(Angle currentAngle, AngularVelocity goalRate) {
            return (Measure<O>)
                    outputUnit.of(
                            internalFeedforward.calculate(
                                    currentAngle.in(Radian), goalRate.in(RadiansPerSecond)));
        }

        @Override
        public Measure<O> calculateStatics(Angle position, double sign) {
            return kS.times(sign).plus(kG.times(Math.cos(position.in(Radian))));
        }
    }
}
