package sham.configs;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;
import monologue.ProceduralStructGenerator;
import monologue.ProceduralStructGenerator.IgnoreStructField;
import sham.ShamMechanism.Friction;
import sham.ShamMechanism.HardLimits;
import sham.ShamMechanism.MechanismDynamics;
import sham.utils.GearRatio;
import wpilibExt.DCMotorExt;

public class ShamMechanismConfig implements StructSerializable {
    public DCMotorExt motor;
    public MomentOfInertia rotorInertia;
    public GearRatio gearRatio;
    public Friction friction;
    @IgnoreStructField public MechanismDynamics dynamics;
    public HardLimits limits;
    public Velocity<VoltageUnit> voltageRamp;
    public double noise;

    public ShamMechanismConfig(
            DCMotorExt motor,
            int motorCount,
            MomentOfInertia rotorInertia,
            GearRatio gearRatio,
            Friction friction,
            MechanismDynamics dynamics,
            HardLimits limits,
            Velocity<VoltageUnit> voltageRamp,
            double noise) {
        this.motor = motor;
        this.rotorInertia = rotorInertia;
        this.gearRatio = gearRatio;
        this.friction = friction;
        this.dynamics = dynamics;
        this.limits = limits;
        this.voltageRamp = voltageRamp;
        this.noise = noise;
    }

    public ShamMechanismConfig(DCMotorExt motor) {
        this.motor = motor;
        this.rotorInertia = KilogramSquareMeters.of(0.01);
        this.gearRatio = GearRatio.reduction(1.0);
        this.friction = Friction.zero();
        this.dynamics = MechanismDynamics.zero();
        this.limits = HardLimits.unbounded();
        this.voltageRamp = Volts.of(600.0).per(Second);
        this.noise = 0.0;
    }

    public ShamMechanismConfig withRotorInertia(MomentOfInertia rotorInertia) {
        this.rotorInertia = rotorInertia;
        return this;
    }

    public ShamMechanismConfig withGearRatio(GearRatio gearRatio) {
        this.gearRatio = gearRatio;
        return this;
    }

    public ShamMechanismConfig withFriction(Friction friction) {
        this.friction = friction;
        return this;
    }

    public ShamMechanismConfig withFriction(
            Voltage staticFrictionVolts, Voltage kineticFrictionVoltage) {
        this.friction = Friction.of(motor, staticFrictionVolts, kineticFrictionVoltage);
        return this;
    }

    public ShamMechanismConfig withDynamics(MechanismDynamics dynamics) {
        this.dynamics = dynamics;
        return this;
    }

    public ShamMechanismConfig withLimits(HardLimits limits) {
        this.limits = limits;
        return this;
    }

    public ShamMechanismConfig withVoltageRamp(Velocity<VoltageUnit> voltageRamp) {
        this.voltageRamp = voltageRamp;
        return this;
    }

    public ShamMechanismConfig withNoise(double noise) {
        this.noise = noise;
        return this;
    }

    public static final Struct<ShamMechanismConfig> struct =
            ProceduralStructGenerator.genObjectNoUnpack(ShamMechanismConfig.class);
}
