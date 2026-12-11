package sham;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;
import org.wpilib.simulation.BatterySim;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.Supplier;

public class ShamBattery {
    private final ConcurrentHashMap<Object, Supplier<Current>> electricalAppliances =
            new ConcurrentHashMap<>();

    public void addElectricalAppliances(Supplier<Current> customElectricalAppliances) {
        this.electricalAppliances.put(new Object(), customElectricalAppliances);
    }

    public void addMechanism(ShamMechanism simMechanism) {
        this.electricalAppliances.put(simMechanism, () -> simMechanism.variables().supplyCurrent());
    }

    public void removeMechanism(ShamMechanism simMechanism) {
        this.electricalAppliances.remove(simMechanism);
    }

    public Voltage getBatteryVoltage() {
        final double[] totalCurrentAmps =
                electricalAppliances.values().stream()
                        .mapToDouble(currentSupplier -> currentSupplier.get().in(Amps))
                        .toArray();

        double batteryVoltageVolts =
                BatterySim.calculateDefaultBatteryLoadedVoltage(totalCurrentAmps);

        return Volts.of(Math.clamp(batteryVoltageVolts, 0, 12));
    }
}
