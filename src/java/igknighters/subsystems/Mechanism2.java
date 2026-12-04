package igknighters.subsystems;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import igknighters.Constants;
import igknighters.RobotLog;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/**
 * TEMPLATE: a mechanism that just spins (rollers, an intake, a feeder, a simple shooter wheel),
 * with a sensor that says whether it's holding a game piece. Placeholder for "Mechanism 2".
 *
 * <p>Same six-part shape as {@link Mechanism1}; read that file's header first. The difference is
 * the control: no position here, only "run at this voltage".
 *
 * <p>If the speed has to be exact (a shooter flywheel), switch the request to {@code
 * VelocityVoltage} (or {@code VelocityTorqueCurrentFOC}, Phoenix Pro) and add Slot0 gains like
 * Mechanism1 has.
 */
public class Mechanism2 implements Mechanism {

    /* ------------------------------------------------------------------------------------ */
    /* 1. Constants                                                                          */
    /* ------------------------------------------------------------------------------------ */

    /* TODO: tune on the robot. Start low. */
    private static final Voltage INTAKE_VOLTAGE = Volts.of(8);
    private static final Voltage HOLD_VOLTAGE = Volts.of(0.5);
    private static final Voltage EJECT_VOLTAGE = Volts.of(-6);

    /** Keep ejecting this long after the sensor stops seeing the piece, so it's fully out */
    private static final Time EJECT_EXTRA_TIME = Seconds.of(0.25);

    /* ------------------------------------------------------------------------------------ */
    /* 2. Hardware                                                                           */
    /* ------------------------------------------------------------------------------------ */

    // ID, bus and port come from Constants, the wiring sheet
    private final TalonFX motor =
            new TalonFX(Constants.CAN.MECHANISM_2_MOTOR, Constants.CAN.MECHANISM_BUS);
    private final DigitalInput beamBreak = new DigitalInput(Constants.DIO.MECHANISM_2_BEAM_BREAK);

    private final VoltageOut request = new VoltageOut(Volts.of(0)).withEnableFOC(true);

    /** What the last command asked for (for logging) */
    private Voltage target = Volts.of(0);

    private final TelemetryTable table = RobotLog.table("Mechanism2");

    /* ------------------------------------------------------------------------------------ */
    /* 3. Constructor                                                                        */
    /* ------------------------------------------------------------------------------------ */

    public Mechanism2() {
        final var config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        // TODO: config.MotorOutput.Inverted so that positive voltage pulls a piece IN
        config.CurrentLimits.withStatorCurrentLimit(Amps.of(40)).withStatorCurrentLimitEnable(true);
        motor.getConfigurator().apply(config);

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /* ------------------------------------------------------------------------------------ */
    /* 4. Readings                                                                           */
    /* ------------------------------------------------------------------------------------ */

    /**
     * @return true when a game piece is inside
     */
    public boolean hasGamePiece() {
        // A beam break reads true while its beam is clear, so a piece in the way reads false.
        // TODO: for a CANrange or a current spike instead, change only this method.
        return !beamBreak.get();
    }

    /* ------------------------------------------------------------------------------------ */
    /* 5. Commands                                                                           */
    /* ------------------------------------------------------------------------------------ */

    private void set(Voltage voltage) {
        target = voltage;
        motor.setControl(request.withOutput(voltage));
    }

    private Command runAt(String name, Voltage voltage) {
        return runRepeatedly(() -> set(voltage)).named("Mechanism2." + name);
    }

    /** Pulls a game piece in. Never ends on its own. */
    public Command intake() {
        return runAt("Intake", INTAKE_VOLTAGE);
    }

    /** Gently holds the piece so it doesn't slide out. Never ends on its own. */
    public Command hold() {
        return runAt("Hold", HOLD_VOLTAGE);
    }

    /** Stops. Never ends on its own. */
    public Command stop() {
        return runAt("Stop", Volts.of(0));
    }

    /**
     * Pushes the piece out. Ends a moment after the sensor says it's gone.
     *
     * <p>This is the pattern for a command with steps: an ordinary method body, top to bottom, that
     * calls {@code coroutine.yield()} wherever it should wait for the next loop.
     */
    public Command eject() {
        return run(coroutine -> {
                    while (hasGamePiece()) { // step 1: until the piece clears the sensor
                        set(EJECT_VOLTAGE);
                        coroutine.yield();
                    }
                    final double stopAt =
                            Utils.getCurrentTimeSeconds() + EJECT_EXTRA_TIME.in(Seconds);
                    while (Utils.getCurrentTimeSeconds() < stopAt) { // step 2: a little longer
                        set(EJECT_VOLTAGE);
                        coroutine.yield();
                    }
                })
                .named("Mechanism2.Eject");
    }

    /* ------------------------------------------------------------------------------------ */
    /* 6. Logging                                                                            */
    /* ------------------------------------------------------------------------------------ */

    /** LOGGING: what this mechanism was told and what it thinks. Runs every loop. */
    private void periodic() {
        table.log("Has Game Piece", hasGamePiece());
        table.log("Target (V)", target.in(Volts));

        final var running = getRunningCommands();
        table.log("Command", running.isEmpty() ? "none" : running.get(0).name());
    }

    /** For the simulation only */
    public TalonFX getMotor() {
        return motor;
    }

    /** For the simulation only */
    public int getBeamBreakChannel() {
        return Constants.DIO.MECHANISM_2_BEAM_BREAK;
    }
}
