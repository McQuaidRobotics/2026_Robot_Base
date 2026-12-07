package igknighters.simulation;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.sim.TalonFXSimState;
import igknighters.subsystems.mechanism1.Mechanism1;
import igknighters.superstructure.Superstructure;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DIOSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SingleJointedArmSim;

/**
 * A pretend superstructure, so the whole robot program (state machine, autos, logging) can be run
 * on a laptop. Robot.java creates this only in the simulator; on the real robot none of this code
 * exists.
 *
 * <h2>How simulation works</h2>
 *
 * The robot code never knows it's being simulated. It talks to the same TalonFX objects as always.
 * Each loop, this class sits "behind" each motor and plays the part of the real world:
 *
 * <pre>
 *   robot code ──setControl()──▶ TalonFX ──voltage──▶ [ physics model ] ──position, velocity──▶ TalonFX ──▶ robot code
 *                                (real class)          (this file)                             (sim state)
 * </pre>
 *
 * So for every motor there are three steps: read the voltage the motor is putting out, step a
 * physics model by one loop, and write the model's position and velocity back into the motor's
 * sensor. The drivetrain does the same thing inside CTRE's code (see {@code
 * CommandSwerveDrivetrain.startSimThread}).
 *
 * <h2>Adding a mechanism</h2>
 *
 * <ol>
 *   <li>Give the mechanism a {@code getMotor()} and grab its {@code getSimState()} here.
 *   <li>Pick a model: {@code SingleJointedArmSim} (pivots), {@code ElevatorSim} (lifts), {@code
 *       FlywheelSim} (spins), {@code DCMotorSim} (anything else). Build it from the mechanism's own
 *       constants so the two can't disagree.
 *   <li>Add its three steps to {@link #update()}, and its current to the battery.
 * </ol>
 *
 * Sensors with no physics (beam breaks, limit switches) are faked with simple rules; see the game
 * piece below.
 */
public class SuperstructureSim {
    /** How long Mechanism 2 must run inward, in the intake position, before a piece "arrives" */
    private static final double SECONDS_TO_INTAKE = 0.75;

    /** How long Mechanism 2 must run outward before the piece "leaves" */
    private static final double SECONDS_TO_EJECT = 0.2;

    private final Superstructure superstructure;

    private final TalonFXSimState mechanism1Motor;
    private final TalonFXSimState mechanism2Motor;
    private final DIOSim beamBreak;

    /* Mechanism 1's physics: an arm with gravity, built from Mechanism1's own constants */
    private final SingleJointedArmSim mechanism1Sim =
            new SingleJointedArmSim(
                    DCMotor.getKrakenX60(1),
                    Mechanism1.GEAR_RATIO,
                    SingleJointedArmSim.estimateMOI(Mechanism1.LENGTH_METERS, Mechanism1.MASS_KG),
                    Mechanism1.LENGTH_METERS,
                    Mechanism1.MIN_ANGLE.in(Radians),
                    Mechanism1.MAX_ANGLE.in(Radians),
                    true, // simulate gravity
                    Mechanism1.STOW.in(Radians) // starts where the real one is assumed to start
                    );

    private boolean hasGamePiece = false;
    private double gamePieceTimer = 0;
    private double lastTime = Utils.getCurrentTimeSeconds();

    public SuperstructureSim(Superstructure superstructure) {
        this.superstructure = superstructure;
        mechanism1Motor = superstructure.mechanism1.getMotor().getSimState();
        mechanism2Motor = superstructure.mechanism2.getMotor().getSimState();
        beamBreak = new DIOSim(superstructure.mechanism2.getBeamBreakChannel());

        Scheduler.getDefault().addPeriodic(this::update);
    }

    /**
     * Starts the robot with a game piece already loaded (a preload), for testing autos. Call it
     * from Robot.java right after creating the sim.
     */
    public void preload() {
        hasGamePiece = true;
    }

    private void update() {
        /*
         * Step by the time that really passed, not an assumed 20 ms. The TalonFX runs Motion
         * Magic in real time, so physics on a different clock would drift from its profile.
         * (Capped, so pausing in a debugger can't cause one giant step.)
         */
        final double now = Utils.getCurrentTimeSeconds();
        final double dt = Math.min(now - lastTime, 0.1);
        lastTime = now;

        final double battery = RoboRioSim.getVInVoltage();
        mechanism1Motor.setSupplyVoltage(battery);
        mechanism2Motor.setSupplyVoltage(battery);

        /* ---- Mechanism 1: voltage in, physics step, position and velocity back out ---- */
        mechanism1Sim.setInputVoltage(mechanism1Motor.getMotorVoltage());
        mechanism1Sim.update(dt);
        /*
         * The motor's rotor turns GEAR_RATIO times for each turn of the mechanism. Its built-in
         * sensor has no idea where the arm is when it powers up: it starts at 0 wherever the arm
         * happens to be (stowed), and Mechanism1's setPosition(STOW) adds the offset on top. So
         * the RAW rotor position is the angle moved since startup, not the angle itself.
         * (With an absolute CANcoder on the joint there's no such offset.)
         */
        final double radiansFromStart = mechanism1Sim.getAngle() - Mechanism1.STOW.in(Radians);
        mechanism1Motor.setRawRotorPosition(Radians.of(radiansFromStart * Mechanism1.GEAR_RATIO));
        mechanism1Motor.setRotorVelocity(
                RadiansPerSecond.of(mechanism1Sim.getVelocity() * Mechanism1.GEAR_RATIO));

        /* ---- Mechanism 2: rollers with nothing to push against just spin with the voltage ---- */
        final double mechanism2Volts = mechanism2Motor.getMotorVoltage();
        mechanism2Motor.setRotorVelocity(RotationsPerSecond.of(mechanism2Volts * 8));

        /* ---- The game piece is pretend: simple rules decide when the beam break sees one ---- */
        final boolean pullingIn =
                mechanism2Volts > 1 && superstructure.mechanism1.isAt(Mechanism1.INTAKE);
        final boolean pushingOut = mechanism2Volts < -1;
        if (!hasGamePiece && pullingIn) {
            gamePieceTimer += dt;
            if (gamePieceTimer > SECONDS_TO_INTAKE) {
                hasGamePiece = true;
                gamePieceTimer = 0;
            }
        } else if (hasGamePiece && pushingOut) {
            gamePieceTimer += dt;
            if (gamePieceTimer > SECONDS_TO_EJECT) {
                hasGamePiece = false;
                gamePieceTimer = 0;
            }
        } else {
            gamePieceTimer = 0;
        }
        beamBreak.setValue(!hasGamePiece); // a beam break reads false when something blocks it

        /*
         * ---- Battery: more current drawn means lower voltage, like the real one ----
         * This makes "SystemStats/BatteryVoltage" in the log move realistically in a simulator
         * log. The drivetrain reads this
         * voltage for its own simulation.
         */
        RoboRioSim.setVInVoltage(
                BatterySim.calculateDefaultBatteryLoadedVoltage(
                        Math.abs(mechanism1Motor.getSupplyCurrent()),
                        Math.abs(mechanism2Motor.getSupplyCurrent())));
    }
}
