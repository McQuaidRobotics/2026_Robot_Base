package igknighters;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import igknighters.subsystems.drivetrain.DriveCommands;
import igknighters.superstructure.Superstructure.State;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.opmode.OpMode;
import org.wpilib.simulation.AddressableLEDSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Starts the whole robot in simulation, then picks and enables every opmode the Driver Station
 * would list, for a few seconds each. Fails if one is missing or anything throws.
 *
 * <p>Also follows a short made-up Choreo path, so the drivetrain's trajectory follower really runs
 * (the example auto's paths don't exist until someone draws them).
 *
 * <p>The libraries here are all 2027 alphas (Choreo's from an unreleased build), so this is the
 * check that they still work together at runtime, not only at compile time.
 */
class OpModeSmokeTest {
    @Test
    void everyOpModeEnables() throws Exception {
        runEveryOpMode(Constants.Hardware.ALL);
    }

    /**
     * The whole check, for a given set of hardware. Call once per test class: HAL, the scheduler
     * and AdvantageKit are global, so each class runs in its own JVM (build.gradle: forkEvery 1).
     */
    /**
     * Runs the simulated robot for a while, at real speed. CTRE's swerve updates its pose on its
     * own thread on the real clock, so racing simulated time ahead of real time starves the
     * drivetrain of pose updates and makes path following overshoot.
     */
    private static void runFor(double seconds) throws InterruptedException {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            SimHooks.stepTiming(0.02);
            Thread.sleep(20);
        }
    }

    /** How far the pose estimate is from where the (simulated) robot really is, in meters */
    private static double estimateError(Robot robot) {
        return robot.drivetrain
                .getState()
                .Pose
                .getTranslation()
                .getDistance(robot.drivetrain.simulatedTruePose().pose().getTranslation());
    }

    static void runEveryOpMode(Constants.Hardware hardware) throws Exception {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();

        final AtomicReference<Throwable> crash = new AtomicReference<>();
        final Robot robot = new Robot(hardware);

        // 1 m straight along +x in 1 s, from (2, 4): speed up to 2 m/s, then slow down (at 4 m/s²;
        // Choreo interpolates with the speeds and accelerations, so they must agree)
        final double[] noForce = new double[4];
        final var path =
                new Trajectory<SwerveSample>(
                        "TestStraight",
                        List.of(
                                new SwerveSample(
                                        0.0, 2.0, 4.0, 0, 0.0, 0, 0, 4.0, 0, 0, noForce, noForce),
                                new SwerveSample(
                                        0.5, 2.5, 4.0, 0, 2.0, 0, 0, -4.0, 0, 0, noForce, noForce),
                                new SwerveSample(
                                        1.0, 3.0, 4.0, 0, 0.0, 0, 0, 0, 0, 0, noForce, noForce)),
                        List.of(),
                        List.of());
        robot.addOpMode(
                RobotMode.AUTONOMOUS,
                "Test: Follow",
                () ->
                        new OpMode() {
                            @Override
                            public void start() {
                                Scheduler.getDefault()
                                        .schedule(
                                                Command.noRequirements(
                                                                co -> {
                                                                    // Vision off: the pretend
                                                                    // cameras' noise (cm) would
                                                                    // blur a driving check.
                                                                    // Test: Vision checks vision.
                                                                    co.fork(robot.vision.ignore());
                                                                    co.await(
                                                                            robot.autoFactory
                                                                                    .resetOdometry(
                                                                                            path));
                                                                    co.await(
                                                                            robot.autoFactory
                                                                                    .trajectoryCmd(
                                                                                            path));
                                                                    co.park(); // vision stays off
                                                                })
                                                        .named("Test.Follow"));
                            }
                        });
        // Drive to a spot 1 m right of where the follow test ends, turned 90°
        final var spot = new Pose2d(3.0, 3.0, Rotation2d.CCW_90DEG);
        robot.addOpMode(
                RobotMode.AUTONOMOUS,
                "Test: DriveTo",
                () ->
                        new OpMode() {
                            @Override
                            public void start() {
                                Scheduler.getDefault()
                                        .schedule(
                                                Command.noRequirements(
                                                                co -> {
                                                                    co.fork(
                                                                            robot.vision
                                                                                    .ignore()); // as above
                                                                    co.await(
                                                                            DriveCommands.driveTo(
                                                                                    robot.drivetrain,
                                                                                    "TestSpot",
                                                                                    () -> spot));
                                                                    co.park(); // vision stays off
                                                                })
                                                        .named("Test.DriveTo"));
                            }
                        });
        // Knock the pose estimate 0.5 m off the truth with a few fake, very trusted measurements;
        // the (pretend) cameras should pull it back. The robot stands still, so it's exact.
        robot.addOpMode(
                RobotMode.AUTONOMOUS,
                "Test: Vision",
                () ->
                        new OpMode() {
                            @Override
                            public void start() {
                                Scheduler.getDefault()
                                        .schedule(
                                                Command.noRequirements(
                                                                co -> {
                                                                    for (int i = 0; i < 10; i++) {
                                                                        final var truth =
                                                                                robot.drivetrain
                                                                                        .simulatedTruePose();
                                                                        robot.drivetrain
                                                                                .addVisionMeasurement(
                                                                                        truth.pose()
                                                                                                .plus(
                                                                                                        new Transform2d(
                                                                                                                0.5,
                                                                                                                0,
                                                                                                                Rotation2d
                                                                                                                        .ZERO)),
                                                                                        truth
                                                                                                .timestamp(),
                                                                                        VecBuilder
                                                                                                .fill(
                                                                                                        0.001,
                                                                                                        0.001,
                                                                                                        1e6));
                                                                        co.yield();
                                                                    }
                                                                })
                                                        .named("Test.KnockEstimate"));
                            }
                        });
        robot.publishOpModes();
        final Thread loop = new Thread(robot::startCompetition, "robot");
        loop.setUncaughtExceptionHandler((t, e) -> crash.set(e));
        loop.setDaemon(true);
        loop.start();
        SimHooks.waitForProgramStart();
        // The loop thread may not have armed its timer yet, and time steps before that are lost.
        // Step until it has visibly run once (its first log output appears).
        final var firstOutput =
                NetworkTableInstance.getDefault()
                        .getTopic("/AdvantageKit/RealOutputs/Superstructure/State");
        for (int i = 0; i < 200 && !firstOutput.exists(); i++) {
            SimHooks.stepTiming(0.02);
            Thread.sleep(10);
        }
        assertTrue(firstOutput.exists(), "the robot loop never ran");

        final Map<String, OpModeOption> opModes = new TreeMap<>();
        for (final var option : DriverStationSim.getOpModeOptions()) {
            opModes.put(option.name, option);
        }
        assertTrue(
                opModes.keySet()
                        .containsAll(
                                List.of(
                                        "Drive",
                                        "Do Nothing",
                                        "Example: Score, Fetch, Score",
                                        "SysId Drivetrain",
                                        "Test: Follow",
                                        "Test: DriveTo",
                                        "Test: Vision")),
                opModes.toString());

        DriverStationSim.setDsAttached(true);
        // Choreo won't start an auto until it knows the alliance (it mirrors paths for red)
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        for (final var opMode : opModes.entrySet()) {
            DriverStationSim.setRobotMode(opMode.getValue().getMode());
            DriverStationSim.setOpMode(opMode.getValue().id);
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            runFor(0.5); // picked, disabled: the opmode is created

            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            final var seen = EnumSet.noneOf(State.class);
            double worstVisionError = 0;
            for (int i = 0; i < 40; i++) { // enabled for 4 s
                runFor(0.1);
                seen.add(robot.superstructure.getState());
                worstVisionError = Math.max(worstVisionError, estimateError(robot));
            }
            // Checked first: a crashed robot loop makes every check below fail confusingly
            if (crash.get() != null) {
                throw new AssertionError(opMode.getKey() + " crashed the robot loop", crash.get());
            }
            assertTrue(loop.isAlive(), opMode.getKey() + " stopped the robot loop");
            if (opMode.getKey().equals("Drive") && hardware.mechanism1() && hardware.mechanism2()) {
                // Holding the preload: the bottom half is solid blue. The top half follows vision
                // instead (no cameras in the sim), so the two halves really are independent.
                final int bottom = Constants.LEDs.BOTTOM_LENGTH;
                final byte[] leds =
                        AddressableLEDSim.getGlobalData(0, bottom + Constants.LEDs.TOP_LENGTH);
                final int bytesPerLed = leds.length / (bottom + Constants.LEDs.TOP_LENGTH);
                final byte[] first = Arrays.copyOfRange(leds, 0, bytesPerLed);
                final byte[] top =
                        Arrays.copyOfRange(leds, bottom * bytesPerLed, (bottom + 1) * bytesPerLed);
                assertEquals((byte) 255, first[2], "bottom isn't blue: " + Arrays.toString(first));
                assertFalse(Arrays.equals(first, top), "top shows the same as the bottom");
            }
            if (opMode.getKey().equals("Test: Follow")) {
                // The path ends at (3, 4); the follower has had 3 s more than it needs. With the
                // drivetrain turned off, the stand-in drives paths perfectly: exactly there.
                final double tolerance = hardware.drivetrain() ? 0.25 : 1e-6;
                final var end = robot.drivetrain.getState().Pose;
                assertEquals(3.0, end.getX(), tolerance, "ended at " + end);
                assertEquals(4.0, end.getY(), tolerance, "ended at " + end);
            }
            if (opMode.getKey().equals("Test: DriveTo")) {
                // DriveTo ends within 5 cm and 3°; this checks it really got there
                final var end = robot.drivetrain.getState().Pose;
                assertEquals(
                        0,
                        end.getTranslation().getDistance(spot.getTranslation()),
                        0.1,
                        "ended at " + end);
                assertEquals(90, end.getRotation().getDegrees(), 5, "ended at " + end);
            }
            if (opMode.getKey().equals("Test: Vision") && hardware.drivetrain()) {
                assertTrue(
                        worstVisionError > 0.3,
                        "the knock didn't move the estimate: " + worstVisionError);
                // Back to within the pretend cameras' noise (about 5-8 cm per frame at these
                // distances)
                assertEquals(0, estimateError(robot), 0.1, "vision didn't pull the estimate back");
            }
            if (opMode.getKey().startsWith("Example")) {
                // With hardware: the sim's preload is scored first. Without: the stand-in intakes
                // a piece in step 3 and scores it in step 4. Either way it reaches SCORING.
                assertTrue(seen.contains(State.SCORING), "auto never scored: " + seen);
            }
        }

        // The dashboard's Scheduler widget lists running commands, and its cancel button works
        final Command forever =
                Command.noRequirements(
                                coroutine -> {
                                    while (true) {
                                        coroutine.yield();
                                    }
                                })
                        .named("Test: Forever");
        final var scheduler = Scheduler.getDefault();
        scheduler.schedule(forever);
        runFor(0.1);
        final var nt = NetworkTableInstance.getDefault();
        assertTrue(
                Arrays.asList(
                                nt.getStringArrayTopic("/Tunables/Scheduler/Names")
                                        .subscribe(new String[0])
                                        .get())
                        .contains("Test: Forever"),
                "the Scheduler widget doesn't list running commands");
        try (var cancel = nt.getIntegerArrayTopic("/Tunables/Scheduler/Cancel/tune").publish()) {
            cancel.set(new long[] {scheduler.runId(forever)});
            runFor(0.1);
        }
        assertFalse(scheduler.isRunning(forever), "the Scheduler widget's cancel didn't work");

        // In the simulator the pretend Limelights stand in for the real ones
        assertNotEquals(
                igknighters.subsystems.vision.Vision.Status.DISCONNECTED,
                robot.vision.status(),
                "the vision simulator isn't standing in for the cameras");

        // AdvantageKit is publishing our outputs live, where AdvantageScope reads them
        for (final String key :
                List.of(
                        "Superstructure/State",
                        "Drive/Pose",
                        "Vision/Mode",
                        "PosePredictor/Predicted",
                        "Scheduler/Running",
                        "Scheduler/Snapshot")) {
            assertTrue(
                    NetworkTableInstance.getDefault()
                            .getTopic("/AdvantageKit/RealOutputs/" + key)
                            .exists(),
                    key + " isn't being logged");
        }

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimHooks.stepTiming(0.1);
        robot.endCompetition();
    }
}
