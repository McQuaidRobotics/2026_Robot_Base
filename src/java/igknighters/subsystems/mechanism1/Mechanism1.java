package igknighters.subsystems.mechanism1;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import igknighters.Constants;
import igknighters.RobotLog;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Angle;

/**
 * TEMPLATE: a mechanism that moves to a position and holds it (an arm, wrist, pivot, turret, or
 * with different units an elevator). Placeholder for "Mechanism 1": here it's a pivoting arm.
 *
 * <h2>The shape every mechanism file follows</h2>
 *
 * <pre>
 *   1. Constants   what's true about the hardware (ratio, limits) and the positions it goes to
 *   2. Hardware    the motor(s), sensors, and the control request, made once
 *   3. Constructor configure the hardware; register periodic() for logging
 *   4. Readings    getAngle(), isAt(...): questions other code may ask
 *   5. Commands    goTo(...): the ONLY way anything moves this mechanism
 *   6. periodic()  logging
 * </pre>
 *
 * <h2>Turning it off</h2>
 *
 * Every mechanism can run with its hardware unplugged, for prototyping the rest of the robot
 * ({@code Constants.HARDWARE}). Then its motor is null: guard each write ({@code if (motor !=
 * null)}), and make each reading report that the last command was done instantly. A copy of this
 * file has to keep that up.
 *
 * <h2>Rules</h2>
 *
 * <ul>
 *   <li>Only this class talks to its motor. Everything else asks through readings and commands.
 *   <li>A mechanism knows nothing about other mechanisms. Rules that involve two of them ("the arm
 *       may not go down while the elevator is low") live in {@code Superstructure}.
 *   <li>Commands tell the motor what to do <b>every loop</b> ({@code runRepeatedly}) and don't end
 *       on their own. The state machine decides when to move on.
 * </ul>
 *
 * <h2>To turn this into a real mechanism</h2>
 *
 * Copy the file, rename the class, then go down the TODOs. For an elevator: heights instead of
 * angles, and Elevator_Static gravity. For an absolute encoder on the joint, use a CANcoder with
 * FusedCANcoder feedback (Phoenix Pro) and delete the setPosition(STOW) line.
 */
public class Mechanism1 implements Mechanism {

    /* ------------------------------------------------------------------------------------ */
    /* 1. Constants                                                                          */
    /* ------------------------------------------------------------------------------------ */

    /** Motor rotations per mechanism rotation. TODO: from CAD. */
    public static final double GEAR_RATIO = 50.0;

    /** For the simulation and the drawing only. TODO: from CAD. */
    public static final double LENGTH_METERS = 0.5;

    public static final double MASS_KG = 3.0;

    /** The furthest the mechanism may travel. The motor refuses to drive past these. */
    public static final Angle MIN_ANGLE = Degrees.of(0);

    public static final Angle MAX_ANGLE = Degrees.of(110);

    /*
     * The positions this mechanism goes to. 0° is horizontal (pointing forward) and 90° is
     * straight up: Arm_Cosine gravity compensation needs that convention.
     * TODO: rename and re-measure for the game. More positions are just more lines.
     */
    public static final Angle STOW = Degrees.of(90);
    public static final Angle INTAKE = Degrees.of(5);
    public static final Angle SCORE = Degrees.of(60);

    /** How close counts as "there" */
    private static final Angle TOLERANCE = Degrees.of(2);

    /* ------------------------------------------------------------------------------------ */
    /* 2. Hardware                                                                           */
    /* ------------------------------------------------------------------------------------ */

    /** null while this mechanism is turned off (see the constructor) */
    private final TalonFX motor;

    /*
     * Motion Magic: a smooth, speed-limited move to a position, run inside the motor controller
     * at 1 kHz. FOC (a Phoenix Pro feature) gives about 15% more torque; it's on for every
     * request in this project. Make one request object and reuse it: creating one every loop
     * makes garbage.
     */
    private final MotionMagicVoltage request =
            new MotionMagicVoltage(Rotations.of(0)).withEnableFOC(true);

    /** Where goTo() last told the motor to go (for logging) */
    private Angle target = STOW;

    private final RobotLog.Table table = RobotLog.table("Mechanism1");

    /* ------------------------------------------------------------------------------------ */
    /* 3. Constructor                                                                        */
    /* ------------------------------------------------------------------------------------ */

    /**
     * @param enabled false to run without this mechanism's hardware ({@code Constants.HARDWARE}):
     *     no motor is created, and it reports doing what it's told instantly (see getAngle)
     */
    public Mechanism1(boolean enabled) {
        // Commands v3 mechanisms have no periodic() of their own, so register one
        Scheduler.getDefault().addPeriodic(this::periodic);

        // ID and bus come from Constants, the wiring sheet
        motor =
                enabled
                        ? new TalonFX(Constants.CAN.MECHANISM_1_MOTOR, Constants.CAN.MECHANISM_BUS)
                        : null;
        if (motor == null) {
            return;
        }

        final var config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        // TODO: config.MotorOutput.Inverted so that positive voltage raises the mechanism

        // With this ratio set, every position the motor reports or accepts is in MECHANISM
        // rotations, so the rest of the file can think in angles of the arm, not of the motor.
        config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        /*
         * Gains, in volts per mechanism rotation. These were tuned against the simulated arm.
         * TODO: retune on the real robot, in this order (Tuner X › Control tab does this live):
         *   kG  the voltage that just holds the arm level
         *   kS  the extra voltage that just starts it moving
         *   kV  12 V / (free speed in mechanism rotations per second)
         *   kP  raise until it reaches the target crisply; kD only if it overshoots
         */
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        config.Slot0.kG = 0.35;
        config.Slot0.kS = 0.1;
        config.Slot0.kV = 6.0;
        config.Slot0.kP = 60.0;
        config.Slot0.kD = 2.0;

        config.MotionMagic.MotionMagicCruiseVelocity = 1.0; // mechanism rotations per second
        config.MotionMagic.MotionMagicAcceleration = 4.0; // mechanism rotations per second²

        // Never drive past the ends, even if something asks for it
        config.SoftwareLimitSwitch.withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_ANGLE)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_ANGLE);

        // Protects the motor and the battery
        config.CurrentLimits.withStatorCurrentLimit(Amps.of(60)).withStatorCurrentLimitEnable(true);

        motor.getConfigurator().apply(config);

        // No absolute sensor: assume the robot is turned on with the mechanism stowed.
        // TODO: with a CANcoder on the joint, delete this line (see the class comment).
        motor.setPosition(STOW);
    }

    /* ------------------------------------------------------------------------------------ */
    /* 4. Readings                                                                           */
    /* ------------------------------------------------------------------------------------ */

    /**
     * @return where the mechanism is right now (measured, not the target)
     */
    public Angle getAngle() {
        // Turned off: "arrived" the moment it's told, so the state machine carries on
        return motor == null ? target : motor.getPosition().getValue();
    }

    /**
     * @return true when the mechanism is at this angle, give or take the tolerance
     */
    public boolean isAt(Angle angle) {
        return getAngle().isNear(angle, TOLERANCE);
    }

    /* ------------------------------------------------------------------------------------ */
    /* 5. Commands                                                                           */
    /* ------------------------------------------------------------------------------------ */

    /**
     * Moves to an angle and holds it there. Never ends on its own.
     *
     * @param name shows up in the log as "Mechanism1.name", so make it say why ("Stow", "Score")
     * @param angle read again every loop, so the target may change while the command runs
     */
    public Command goTo(String name, Supplier<Angle> angle) {
        return runRepeatedly(
                        () -> {
                            target = angle.get();
                            if (motor != null) {
                                motor.setControl(request.withPosition(target));
                            }
                        })
                .named("Mechanism1." + name);
    }

    /** Moves to a fixed angle and holds it there. Never ends on its own. */
    public Command goTo(String name, Angle angle) {
        return goTo(name, () -> angle);
    }

    /* ------------------------------------------------------------------------------------ */
    /* 6. Logging                                                                            */
    /* ------------------------------------------------------------------------------------ */

    /**
     * LOGGING: what this mechanism was told and what it thinks. Runs every loop.
     *
     * <p>Log decisions here (target, at target, which command is running). The motor's own signals
     * (current, temperature, voltage, faults) are already in the .hoot file at full rate; don't
     * copy them here.
     */
    private void periodic() {
        table.log("Angle (deg)", getAngle().in(Degrees));
        table.log("Target (deg)", target.in(Degrees));
        table.log("At Target", isAt(target));

        // Which command has the mechanism right now ("Mechanism1.Stow"), or "none"
        final var running = getRunningCommands();
        table.log("Command", running.isEmpty() ? "none" : running.get(0).name());
    }

    /**
     * For the simulation only (see {@code simulation/SuperstructureSim}). null while turned off.
     */
    public TalonFX getMotor() {
        return motor;
    }
}
