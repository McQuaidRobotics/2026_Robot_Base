package igknighters.subsystems.vision;

import com.limelightvision.IMUMode;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;
import igknighters.Constants;
import igknighters.RobotLog;
import igknighters.subsystems.drivetrain.Drivetrain;
import igknighters.util.Requests;
import java.util.Map;
import java.util.Random;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.Units;
import org.wpilib.util.Alert;

/**
 * The Limelights. Every camera frame that shows AprilTags is an offer: "I think the robot is HERE".
 * This class decides which offers to believe, and hands those to the CTRE drivetrain, which blends
 * them with the wheels and the gyro into one position ("Drive/Pose").
 *
 * <pre>
 *   drivetrain heading ──▶ every Limelight           (MegaTag2 needs to know which way we face)
 *
 *   each camera frame ──▶ FILTERS: believable? ──no──▶ logged with the reason, then dropped
 *                              │ yes
 *                              ▼
 *                         TRUST: how much?  ──▶ drivetrain.addVisionMeasurement(pose, time, trust)
 * </pre>
 *
 * <p>In 2026 this was LimeLightVisionReal: MegaTag 2 from every camera, averaged, with no filtering
 * beyond "saw a tag". LimelightLib 2 has filtering and trust built in, so here each rule is one
 * line of configuration ({@link #filters}) and the library does the checking. The numbers are
 * starting values, not tuned on our robot.
 *
 * <p>This isn't a {@code Mechanism}: it has no motors, so nothing ever needs to "require" it.
 *
 * <h2>The two ways a Limelight works out a pose</h2>
 *
 * <ul>
 *   <li><b>MegaTag 1</b>: from the tags alone. Needs no help from the robot, and can find the
 *       heading as well as the position, but one far-away tag can fool it.
 *   <li><b>MegaTag 2</b>: from the tags plus our gyro heading. Steadier, but only as good as the
 *       gyro, and wrong while the robot spins fast. What we ran in 2026.
 * </ul>
 *
 * Pick one with {@link #MODE}. Either way the cameras' heading is never used: the gyro is better.
 *
 * <h2>Before the cameras work on the robot</h2>
 *
 * <ol>
 *   <li>Give each camera its name and mounting position on its web page, and list the name in
 *       {@code Constants.Vision.CAMERAS}.
 *   <li>Upload the season's AprilTag field map to each camera.
 *   <li>Drive around with tags in view and compare "Vision/&lt;camera&gt;/Pose" with "Drive/Pose"
 *       in AdvantageScope. They should sit on top of each other. If one camera is off, its mounting
 *       numbers are wrong.
 * </ol>
 *
 * <h2>Logging</h2>
 *
 * Each camera's raw data is in the .wpilog already: it lives in NetworkTables under the camera's
 * name ("/limelight-back/..."), and RobotLog logs all of NetworkTables. What's logged below is what
 * WE decided: used or not, and why not.
 */
public class Vision {

    /* ------------------------------------------------------------------------------------ */
    /* Settings (starting values; TODO: tune on the robot)                                  */
    /* ------------------------------------------------------------------------------------ */

    /** Which pose the cameras are asked for. See the class comment. */
    public enum Mode {
        MEGATAG_1(PoseEstimateType.MT1_WPIBLUE),
        MEGATAG_2(PoseEstimateType.MT2_WPIBLUE);

        private final PoseEstimateType type;

        Mode(PoseEstimateType type) {
            this.type = type;
        }
    }

    private static final Mode MODE = Mode.MEGATAG_2;

    /** MegaTag 2 only: ignore the cameras while the robot spins faster than this */
    private static final double MAX_TURN_RATE_ROTATIONS_PER_SECOND = 1.0;

    /**
     * FILTERS and TRUST, shared by both modes. An estimate that fails any filter is dropped.
     *
     * <p>Trust is a "standard deviation" in meters: roughly how far off we expect the estimate to
     * be. Bigger = believe it less. It grows with distance and shrinks with more tags in view:
     *
     * <pre>
     *   trust = 0.7 × distance^1.2 ÷ tags      but never below 0.3 m or above 6 m
     *
     *   1 tag  at 2 m ─▶ 1.6 m (a nudge)       2 tags at 2 m ─▶ 0.8 m
     *   1 tag  at 4 m ─▶ 3.7 m (barely)        2 tags at 4 m ─▶ 1.8 m
     * </pre>
     */
    private static PoseEstimateConfig filters() {
        return new PoseEstimateConfig()
                /* Believable? */
                .withMinAvgTagArea(
                        0.08) // tags smaller than this (% of the image) are too far to read well
                .withMaxAvgTagDistance(5.0) // meters
                .withFieldBounds(Constants.Field.LENGTH_METERS, Constants.Field.WIDTH_METERS)
                .withFieldBoundsMargin(
                        0.5) // the robot can't be more than this far outside the field
                /* How much? */
                .withStdDevXY(0.7, 0.3, 6.0) // base, smallest, largest (meters)
                .withStdDevDistanceScaling(1.2) // distance^1.2
                .withStdDevTagCountDivision(1.0) // ÷ tags
                .withStdDevTheta(PoseEstimateConfig.UNTRUSTED); // never take heading from a camera
    }

    /** MegaTag 1 adds: a lone tag must be unambiguous (it can look the same from two places) */
    private static final PoseEstimateConfig MEGATAG_1_FILTERS =
            filters().withMaxSingleTagAmbiguity(0.2);

    /**
     * MegaTag 2 adds nothing: one tag is enough, as in 2026. Add .withMinTagCount(2) if it jumps.
     */
    private static final PoseEstimateConfig MEGATAG_2_FILTERS = filters();

    /* ------------------------------------------------------------------------------------ */
    /* The cameras                                                                           */
    /* ------------------------------------------------------------------------------------ */

    /** One camera, with the things that go with it */
    private record Camera(String name, Limelight limelight, RobotLog.Table table) {}

    private final Camera[] cameras;
    private final Drivetrain drivetrain;
    private final RobotLog.Table table = RobotLog.table("Vision");

    /** Shows on the dashboard (and in the log) while any camera isn't answering, and names which */
    private final Alert disconnectedAlert =
            new Alert("Vision", "Limelight not connected", Alert.Level.MEDIUM);

    /** False while something has asked us not to believe the cameras (see {@link #ignore()}) */
    private boolean trusted = true;

    /**
     * SIMULATOR ONLY: where each pretend camera looks, by name (see VisionSimulator). TODO: match
     * the real mounting. A camera not listed looks forward.
     */
    private static final Map<String, VisionSimulator.Camera> SIM_CAMERAS =
            Map.of(
                    "limelight", new VisionSimulator.Camera(0, 60, 5),
                    "limelight-intake", new VisionSimulator.Camera(0, 60, 5),
                    "limelight-back", new VisionSimulator.Camera(180, 60, 5),
                    "limelight-left", new VisionSimulator.Camera(90, 60, 5));

    /** The pretend cameras, in the simulator; null on the robot */
    private final VisionSimulator simulator;

    public Vision(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        simulator =
                RobotBase.isSimulation()
                        ? new VisionSimulator(
                                VisionSimulator.loadTags("apriltags/2026-rebuilt.json"),
                                drivetrain::simulatedTruePose,
                                new Random(3173)) // same noise every run: repeatable sims
                        : null;

        final var names = Constants.Vision.CAMERAS;
        cameras = new Camera[names.length];
        for (int i = 0; i < names.length; i++) {
            final String name = names[i];

            // Name only: the mounting position stays whatever the camera's web page says
            final var limelight =
                    new Limelight(name)
                            .withPoseEstimateConfig_MT1(MEGATAG_1_FILTERS)
                            .withPoseEstimateConfig_MT2(MEGATAG_2_FILTERS);

            limelight.setIMUAssistAlpha(
                    0.1); // 2026 value (only used by the INTERNAL_*_ASSIST modes)

            if (Constants.Vision.TAG_IDS.length > 0) {
                limelight.setFiducialIDFiltersOverride(Constants.Vision.TAG_IDS);
            }

            cameras[i] = new Camera(name, limelight, table.getTable(name));
        }

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /* ------------------------------------------------------------------------------------ */
    /* Turning vision off                                                                    */
    /* ------------------------------------------------------------------------------------ */

    /**
     * Stops believing the cameras for as long as this command runs, and starts again when it ends.
     * The robot then knows where it is from the wheels and gyro alone.
     *
     * <p>For an operator switch when a camera is clearly wrong in a match, or an auto that would
     * rather drift a little than take one bad estimate mid-path. The cameras keep running and keep
     * being logged, so the log still shows what vision <i>would</i> have said.
     */
    public Command ignore() {
        return Requests.hold("Vision.Ignore", ignoring -> trusted = !ignoring);
    }

    /**
     * @return true when the cameras' estimates are being used
     */
    public boolean isTrusted() {
        return trusted;
    }

    /** Vision at a glance, worst first. Shown on the top LED strip (see Robot). */
    public enum Status {
        /** A camera isn't answering: check its cable and power */
        DISCONNECTED,
        /** The cameras are being ignored on purpose (see {@link #ignore()}) */
        IGNORED,
        /** Working, but no estimate used lately: no tags in view, or all of them rejected */
        NO_TAGS,
        /** An estimate was used within the last half second */
        LOCKED
    }

    /** How long after the last used estimate vision still counts as LOCKED (loops of 20 ms) */
    private static final int LOCKED_FOR_LOOPS = 25;

    private Status status = Status.DISCONNECTED;
    private int loopsSinceUsed = LOCKED_FOR_LOOPS;

    public Status status() {
        return status;
    }

    /* ------------------------------------------------------------------------------------ */
    /* Every loop                                                                            */
    /* ------------------------------------------------------------------------------------ */

    /**
     * As in 2026: while disabled, the cameras slow down (throttle) to stay cool, and a Limelight 4
     * keeps seeding its own gyro from ours. Once enabled they run at full rate and use our gyro.
     */
    private void applyEnabledSettings(boolean enabled) {
        for (final Camera camera : cameras) {
            camera.limelight().setThrottle(enabled ? 0 : 300);
            camera.limelight()
                    .setIMUMode(enabled ? IMUMode.EXTERNAL : IMUMode.EXTERNAL_SEED_INTERNAL);
        }
    }

    private Boolean wasEnabled =
            null; // null until the first loop, so the settings apply at startup

    private void periodic() {
        final boolean enabled = RobotState.isEnabled();
        if (wasEnabled == null || enabled != wasEnabled) {
            applyEnabledSettings(enabled);
            wasEnabled = enabled;
        }

        final var driveState = drivetrain.getState();
        final double turnRate = Units.radiansToRotations(driveState.Velocity.omega);

        // One call tells every camera which way the robot faces (and how fast it's turning)
        Limelight.setSharedRobotOrientation(
                driveState.Pose.getRotation().getDegrees(),
                Units.rotationsToDegrees(turnRate),
                0,
                0,
                0,
                0);

        final boolean turningTooFast =
                MODE == Mode.MEGATAG_2 && Math.abs(turnRate) > MAX_TURN_RATE_ROTATIONS_PER_SECOND;

        String disconnected = "";
        boolean anyUsed = false;
        for (final Camera camera : cameras) {
            if (simulator != null) {
                anyUsed |= simulate(camera);
                continue;
            }

            final boolean connected = camera.limelight().isConnected();
            if (!connected) {
                disconnected += " " + camera.name();
            }

            /*
             * Cameras can send several frames per robot loop, so take every frame that arrived
             * since last time, not just the newest: each one that passes makes the pose better.
             */
            int used = 0;
            String rejection = connected ? "no new frame" : "not connected";
            Pose2d lastPose = null;

            for (final PoseEstimate estimate :
                    camera.limelight().readPoseEstimateQueue(MODE.type)) {
                rejection = reasonToReject(estimate, turningTooFast);
                lastPose = estimate.pose;
                if (rejection.isEmpty()) {
                    // estimate.stdDevs is the TRUST worked out by filters() for this frame
                    drivetrain.addVisionMeasurement(
                            estimate.pose, estimate.timestampSeconds, estimate.stdDevs);
                    used++;
                }
                camera.table().log("Tag Count", estimate.fieldedTagCount);
                camera.table().log("Avg Tag Distance (m)", estimate.avgTagDistanceMeters);
                camera.table().log("Trust (m)", estimate.stdDevs.get(0));
            }

            /* LOGGING: what we decided about this camera this loop */
            camera.table().log("Connected", connected);
            camera.table().log("Used", used > 0);
            anyUsed |= used > 0;
            camera.table().log("Rejection", rejection); // of the newest frame; "" = used
            if (lastPose != null) {
                // Only when there is one: a made-up (0, 0) would look like a pose jump in the log
                camera.table().log("Pose", lastPose, Pose2d.struct);
            }
        }

        disconnectedAlert.setText("Limelight not connected:" + disconnected);
        disconnectedAlert.set(!disconnected.isEmpty());

        loopsSinceUsed = anyUsed ? 0 : loopsSinceUsed + 1;
        if (!disconnected.isEmpty()) {
            status = Status.DISCONNECTED;
        } else if (!trusted) {
            status = Status.IGNORED;
        } else if (loopsSinceUsed < LOCKED_FOR_LOOPS) {
            status = Status.LOCKED;
        } else {
            status = Status.NO_TAGS;
        }

        table.log("Mode", MODE.name());
        table.log("Trusted", trusted);
        table.log("Status", status.name());
    }

    /**
     * SIMULATOR ONLY: one pretend camera's frame, used and logged the way a real one is.
     *
     * @return true if its estimate was used
     */
    private boolean simulate(Camera camera) {
        final var seen =
                simulator.estimate(
                        SIM_CAMERAS.getOrDefault(
                                camera.name(), new VisionSimulator.Camera(0, 60, 5)));
        final String rejection =
                seen.isEmpty() ? "no tags in view" : trusted ? "" : "vision ignored";
        seen.ifPresent(
                estimate -> {
                    camera.table().log("Tag Count", estimate.tagCount());
                    camera.table().log("Avg Tag Distance (m)", estimate.nearestTagMeters());
                    camera.table().log("Trust (m)", estimate.stdDevMeters());
                    camera.table().log("Pose", estimate.pose(), Pose2d.struct);
                    if (rejection.isEmpty()) {
                        drivetrain.addVisionMeasurement(
                                estimate.pose(),
                                estimate.timestamp(), // when that pose was true
                                VecBuilder.fill(
                                        estimate.stdDevMeters(), estimate.stdDevMeters(), 1e6));
                    }
                });
        camera.table().log("Connected", true);
        camera.table().log("Used", rejection.isEmpty());
        camera.table().log("Rejection", rejection);
        return rejection.isEmpty();
    }

    /**
     * Why this estimate shouldn't be used, in words for the log, or "" if it should be.
     *
     * <p>When the robot mis-aims in a match, this is how to tell "vision was wrong" from "vision
     * was ignored".
     */
    private String reasonToReject(PoseEstimate estimate, boolean turningTooFast) {
        if (!estimate.isValid()) {
            // The library's filters said no: "TAG_AREA", "TAG_DISTANCE|FIELD_BOUNDS", ...
            final String flags = PoseEstimateConfig.describeRejection(estimate.rejectionFlags);
            return flags.isEmpty() ? "no tags" : flags;
        }
        if (turningTooFast) {
            return "turning too fast";
        }
        if (!trusted) {
            return "vision ignored";
        }
        /*
         * TODO (season): rules about THIS year's field go here, as more "if ... return" lines.
         * For REBUILT (2026) that would be: ignore vision while crossing the bump, where the robot tilts and the
         * cameras see the tags from the wrong angle:
         *     if (Field.inBumpZone(drivetrain.getState().Pose)) return "on the bump";
         */
        return "";
    }
}
