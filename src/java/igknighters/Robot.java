package igknighters;

import static org.wpilib.units.Units.*;

import choreo.commands3.AutoFactory;
import com.ctre.phoenix6.swerve.SwerveRequest;
import igknighters.simulation.SuperstructureSim;
import igknighters.subsystems.drivetrain.Drivetrain;
import igknighters.subsystems.drivetrain.NoDrivetrain;
import igknighters.subsystems.leds.Leds;
import igknighters.subsystems.vision.Vision;
import igknighters.superstructure.Superstructure;
import igknighters.util.PosePredictor;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.util.Color;

/**
 * The robot: the hardware and helpers that every opmode shares. Start reading the project here.
 *
 * <h2>Map of the project</h2>
 *
 * <pre>
 *   Robot.java              (this file) builds everything once, runs the scheduler every loop
 *   Constants.java          CAN IDs, ports, camera names: the wiring sheet
 *   RobotLog.java           logging (AdvantageKit): starts it, and how to log
 *   SwerveTelemetry.java    logging for the drivetrain
 *
 *   RobotIdentity.java      which robot this is (by serial number), and its swerve constants
 *   generated/              one TunerConstants file per robot, written by Tuner X. Don't edit.
 *   subsystems/             one folder per subsystem: its hardware, its readings, its commands
 *       drivetrain/               Drivetrain: what the code may ask of the drivetrain, two versions:
 *                                   CommandSwerveDrivetrain  the swerve (CTRE), Choreo following
 *                                   NoDrivetrain             stand-in while it's turned off
 *       mechanism1/               TEMPLATE: goes to positions (arm, elevator, wrist)
 *       mechanism2/               TEMPLATE: spins (intake, rollers), with a game piece sensor
 *       vision/                   the Limelights (LimelightLib 2)
 *       leds/                     the LED strip: top half vision, bottom half superstructure
 *   superstructure/         Superstructure.java: the state machine that runs the mechanisms together
 *   simulation/             pretend physics, only used on a laptop
 *   util/                   Requests.java: the "ask, don't do" command that buttons and autos use
 *                           PosePredictor.java: where the robot will be a moment from now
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
public class Robot extends LoggedOpModeRobot {
    /** Top driving speed, in meters per second */
    public final double maxSpeed = RobotIdentity.get().speedAt12Volts.in(MetersPerSecond);

    /** Top turning speed (3 rotations per second, as in 2026), in radians per second */
    public final double maxAngularRate = RotationsPerSecond.of(3).in(RadiansPerSecond);

    /* ---- Controllers ---- */
    public final CommandXboxController controller =
            new CommandXboxController(Constants.Controllers.DRIVER_PORT);

    /* ---- Hardware ---- */
    /** The swerve drive, or a stand-in while it's turned off ({@code Constants.HARDWARE}) */
    public final Drivetrain drivetrain;

    /** Every mechanism except the drivetrain, run by a state machine */
    public final Superstructure superstructure;

    /**
     * The Limelights. Feeds the drivetrain's position estimate on its own; opmodes can only switch
     * it off.
     */
    public final Vision vision;

    /** The LED strip. What each half shows is set up in the constructor. */
    public final Leds leds = new Leds();

    /**
     * Where the robot will be a moment from now, for aiming while moving. Updated every loop below;
     * ask it with {@code posePredictor.predict(seconds)}.
     */
    public final PosePredictor posePredictor = new PosePredictor();

    /**
     * Choreo. Autos build their trajectories from this (see {@code opmodes/auto}). Paths are drawn
     * for the BLUE alliance in the Choreo app; with flipping on they're mirrored on red. Trajectory
     * files go in src/main/deploy/choreo/.
     */
    public final AutoFactory autoFactory;

    private final RobotLog.Table predictorLog = RobotLog.table("PosePredictor");

    private final Scheduler scheduler = Scheduler.getDefault();

    /** The robot, with whatever hardware {@code Constants.HARDWARE} says is plugged in */
    public Robot() {
        this(Constants.HARDWARE);
    }

    /**
     * @param hardware which hardware is plugged in; the rest is stood in for (see Constants)
     */
    public Robot(Constants.Hardware hardware) {
        // LOGGING: start AdvantageKit first, saying loudly if anything is turned off
        RobotLog.start(hardware.off());

        drivetrain =
                hardware.drivetrain()
                        ? RobotIdentity.get().createDrivetrain.get()
                        : new NoDrivetrain();
        superstructure = new Superstructure(hardware);
        vision = new Vision(drivetrain);
        autoFactory =
                new AutoFactory(
                        () -> drivetrain.getState().Pose,
                        drivetrain::resetPose,
                        drivetrain::followTrajectory,
                        true,
                        drivetrain,
                        // Choreo says when each path starts and stops: the predictor uses the path
                        (path, starting) ->
                                posePredictor.setPath(
                                        starting ? path : null,
                                        MatchState.getAlliance().orElse(Alliance.BLUE)
                                                == Alliance.RED,
                                        // the drivetrain's clock, which the predictor is fed
                                        drivetrain.getState().Timestamp));

        new SwerveTelemetry(drivetrain);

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
        RobotLog.logCommandEvents(scheduler);
        RobotLog.showScheduler(scheduler);
        scheduler.schedule(autoFactory.warmupCmd());

        setUpLeds();

        /*
         * SIMULATION: on a laptop, put pretend physics behind the mechanisms' motors. The
         * drivetrain simulates itself (see CommandSwerveDrivetrain.startSimThread).
         */
        // (It models the mechanisms together, so it needs them all; one that's off fakes itself.)
        if (isSimulation() && hardware.mechanism1() && hardware.mechanism2()) {
            final var sim = new SuperstructureSim(superstructure);
            sim.preload(); // start with a game piece, like a match. Remove to start empty.
        }
    }

    /**
     * What the LEDs show. Set up here, not in an opmode, so it works all the time, disabled too.
     * Each half follows its own state; neither knows about the other.
     */
    private void setUpLeds() {
        // TOP: vision, worst problem first
        leds.top.setDefaultCommand(
                leds.top.show(
                        () ->
                                switch (vision.status()) {
                                    case DISCONNECTED ->
                                            LEDPattern.solid(Color.RED).blink(Seconds.of(0.25));
                                    case IGNORED -> LEDPattern.solid(Color.ORANGE);
                                    case NO_TAGS -> LEDPattern.solid(Color.YELLOW);
                                    case LOCKED -> LEDPattern.solid(Color.GREEN);
                                }));

        // BOTTOM: the superstructure's state
        leds.bottom.setDefaultCommand(
                leds.bottom.show(
                        () ->
                                switch (superstructure.getState()) {
                                    case IDLE -> Leds.allianceColor();
                                    case INTAKING ->
                                            LEDPattern.solid(Color.YELLOW).breathe(Seconds.of(1));
                                    case HOLDING -> LEDPattern.solid(Color.BLUE);
                                    case SCORING -> LEDPattern.solid(Color.RED);
                                }));

        // Got a game piece: flash the bottom green for a second (the top keeps showing vision)
        new Trigger(superstructure::hasGamePiece)
                .onTrue(
                        leds.bottom.flash(
                                LEDPattern.solid(Color.GREEN).blink(Seconds.of(0.1)),
                                Seconds.of(1)));
    }

    @Override
    public void robotPeriodic() {
        // Reads the buttons, runs each scheduled command for one step, and every registered
        // periodic
        // (AdvantageKit logs the loop time, battery and Driver Station around this by itself)
        scheduler.run();
        RobotLog.logScheduler(scheduler);
        updatePosePredictor();
    }

    /** Feeds the pose predictor the newest drivetrain state, and logs how it's doing */
    private void updatePosePredictor() {
        final var state = drivetrain.getState();
        // The drivetrain reports speed relative to the robot; the predictor wants it on the field
        final Translation2d fieldVelocity =
                new Translation2d(state.Velocity.vx, state.Velocity.vy)
                        .rotateBy(state.Pose.getRotation());
        posePredictor.update(
                state.Pose,
                new ChassisVelocities(
                        fieldVelocity.getX(), fieldVelocity.getY(), state.Velocity.omega),
                state.Timestamp);

        /* LOGGING: the prediction (a "ghost" robot in AdvantageScope), and how wrong it turned out */
        predictorLog.log(
                "Predicted",
                posePredictor.predict(PosePredictor.CHECK_LOOKAHEAD_SECONDS),
                Pose2d.struct);
        predictorLog.log("Error (m)", posePredictor.getErrorMeters());
        predictorLog.log("Error (deg)", posePredictor.getErrorDegrees());
    }
}
