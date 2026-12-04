package igknighters;

import static org.wpilib.units.Units.*;

import choreo.commands3.AutoFactory;
import com.ctre.phoenix6.swerve.SwerveRequest;
import igknighters.generated.TunerConstants;
import igknighters.simulation.SuperstructureSim;
import igknighters.subsystems.CommandSwerveDrivetrain;
import igknighters.subsystems.Vision;
import igknighters.superstructure.Superstructure;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.framework.OpModeRobot;

/**
 * The robot: the hardware and helpers that every opmode shares. Start reading the project here.
 *
 * <h2>Map of the project</h2>
 *
 * <pre>
 *   Robot.java              (this file) builds everything once, runs the scheduler every loop
 *   Constants.java          CAN IDs, ports, camera names: the wiring sheet
 *   RobotLog.java           logging: starts the log files, logs robot-wide numbers
 *   SwerveTelemetry.java    logging for the drivetrain
 *
 *   generated/              TunerConstants.java, written by Tuner X. Regenerate, don't edit.
 *   subsystems/             one file per mechanism: its motor, its readings, its commands
 *       CommandSwerveDrivetrain   the swerve drive (CTRE), including Choreo trajectory following
 *       Mechanism1                TEMPLATE: goes to positions (arm, elevator, wrist)
 *       Mechanism2                TEMPLATE: spins (intake, rollers), with a game piece sensor
 *       Vision                    the Limelights (LimelightLib 2)
 *   superstructure/         Superstructure.java: the state machine that runs the mechanisms together
 *   simulation/             pretend physics, only used on a laptop
 *   util/                   Requests.java: the "ask, don't do" command that buttons and autos use
 *   opmodes/                what shows up in the Driver Station's opmode list
 *       teleop/DriveTeleop        the driver's controls
 *       auto/...                  one file per autonomous routine (Choreo)
 *       utility/SysIdUtility      drivetrain characterization
 * </pre>
 *
 * <h2>Who is allowed to do what</h2>
 *
 * <pre>
 *   opmodes  ──ask──▶  Superstructure (requests)  ──commands──▶  mechanisms  ──▶  motors
 *   opmodes  ──commands──▶  drivetrain (driving, or Choreo trajectories)
 * </pre>
 *
 * Opmodes never touch a motor, and mechanisms never look at a controller. That is what lets teleop,
 * auto and the simulator all run the exact same mechanism code.
 *
 * <h2>Opmodes</h2>
 *
 * Every class in {@code igknighters.opmodes} marked {@code @Teleop}, {@code @Autonomous} or
 * {@code @Utility} is found automatically and listed on the Driver Station. One is created when
 * it's picked, and the buttons and commands it sets up only work while it's picked. Anything set up
 * here, in the Robot constructor, applies all the time.
 */
public class Robot extends OpModeRobot {
    /** Top driving speed, in meters per second */
    public final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

    /** Top turning speed (3 rotations per second, as in 2026), in radians per second */
    public final double maxAngularRate = RotationsPerSecond.of(3).in(RadiansPerSecond);

    /* ---- Controllers ---- */
    public final CommandXboxController controller =
            new CommandXboxController(Constants.Controllers.DRIVER_PORT);

    /* ---- Hardware ---- */
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /** Every mechanism except the drivetrain, run by a state machine */
    public final Superstructure superstructure = new Superstructure();

    /**
     * The Limelights. Feeds the drivetrain's position estimate on its own; opmodes can only switch
     * it off.
     */
    public final Vision vision = new Vision(drivetrain);

    /**
     * Choreo. Autos build their trajectories from this (see {@code opmodes/auto}). Paths are drawn
     * for the BLUE alliance in the Choreo app; with flipping on they're mirrored on red. Trajectory
     * files go in src/main/deploy/choreo/.
     */
    public final AutoFactory autoFactory =
            new AutoFactory(
                    () -> drivetrain.getState().Pose,
                    drivetrain::resetPose,
                    drivetrain::followTrajectory,
                    true,
                    drivetrain);

    private final Scheduler scheduler = Scheduler.getDefault();

    public Robot() {
        // LOGGING: start the log files
        RobotLog.start();

        // LOGGING: the drivetrain hands its state to SwerveTelemetry every odometry update
        final var swerveTelemetry = new SwerveTelemetry(drivetrain.getKinematics());
        drivetrain.registerTelemetry(swerveTelemetry::telemeterize);

        // While disabled, let the drive motors go to their neutral mode, whichever opmode is picked
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled()
                .whileTrue(drivetrain.applyRequest("Drivetrain.DisabledIdle", () -> idle));

        /*
         * When nothing else is driving, hold still. Without this, the last request stays applied:
         * a Choreo path ends by sending its final sample once, and the robot would keep creeping
         * at that sample's correction speed for the rest of auto. A default set inside an opmode
         * (DriveTeleop's stick driving) replaces this only while that opmode runs.
         */
        final var stop = new SwerveRequest.ApplyRobotVelocity(); // zero velocity
        drivetrain.setDefaultCommand(drivetrain.applyRequest("Drivetrain.Stop", () -> stop));

        // Run Choreo's code once while disabled, so the first real trajectory doesn't stall on
        // loading
        scheduler.schedule(autoFactory.warmupCmd());

        /*
         * SIMULATION: on a laptop, put pretend physics behind the mechanisms' motors. The
         * drivetrain simulates itself (see CommandSwerveDrivetrain.startSimThread).
         */
        if (isSimulation()) {
            final var sim = new SuperstructureSim(superstructure);
            sim.preload(); // start with a game piece, like a match. Remove to start empty.
        }
    }

    @Override
    public void robotPeriodic() {
        final long loopStart = System.nanoTime();

        // Reads the buttons, runs each scheduled command for one step, and every registered
        // periodic
        scheduler.run();

        // LOGGING: robot-wide numbers, last, so the loop time covers the whole loop
        RobotLog.periodic((System.nanoTime() - loopStart) / 1e6);
    }
}
