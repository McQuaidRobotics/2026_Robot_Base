package igknighters;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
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
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();

        final AtomicReference<Throwable> crash = new AtomicReference<>();
        final Robot robot = new Robot();

        // 1 m straight along +x in 1 s, from (2, 4): speed up to 2 m/s, then slow down
        final double[] noForce = new double[4];
        final var path =
                new Trajectory<SwerveSample>(
                        "TestStraight",
                        List.of(
                                new SwerveSample(
                                        0.0, 2.0, 4.0, 0, 0.0, 0, 0, 0, 0, 0, noForce, noForce),
                                new SwerveSample(
                                        0.5, 2.5, 4.0, 0, 2.0, 0, 0, 0, 0, 0, noForce, noForce),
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
                                                                    co.await(
                                                                            robot.autoFactory
                                                                                    .resetOdometry(
                                                                                            path));
                                                                    co.await(
                                                                            robot.autoFactory
                                                                                    .trajectoryCmd(
                                                                                            path));
                                                                })
                                                        .named("Test.Follow"));
                            }
                        });
        robot.publishOpModes();
        final Thread loop = new Thread(robot::startCompetition, "robot");
        loop.setUncaughtExceptionHandler((t, e) -> crash.set(e));
        loop.setDaemon(true);
        loop.start();
        SimHooks.waitForProgramStart();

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
                                        "Test: Follow")),
                opModes.toString());

        DriverStationSim.setDsAttached(true);
        // Choreo won't start an auto until it knows the alliance (it mirrors paths for red)
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        for (final var opMode : opModes.entrySet()) {
            DriverStationSim.setRobotMode(opMode.getValue().getMode());
            DriverStationSim.setOpMode(opMode.getValue().id);
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            SimHooks.stepTiming(0.5); // picked, disabled: the opmode is created

            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            final var seen = EnumSet.noneOf(State.class);
            for (int i = 0; i < 40; i++) { // enabled for 4 s
                SimHooks.stepTiming(0.1);
                seen.add(robot.superstructure.getState());
            }
            if (opMode.getKey().equals("Drive")) {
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
                // The path ends at (3, 4); the follower has had 3 s more than it needs
                final var end = robot.drivetrain.getState().Pose;
                assertEquals(3.0, end.getX(), 0.25, "ended at " + end);
                assertEquals(4.0, end.getY(), 0.25, "ended at " + end);
            }
            if (opMode.getKey().startsWith("Example")) {
                // The sim starts with a preload, and the auto's first step scores it
                assertTrue(seen.contains(State.SCORING), "auto never scored: " + seen);
            }

            assertNull(crash.get(), () -> opMode.getKey() + " crashed: " + crash.get());
            assertTrue(loop.isAlive(), opMode.getKey() + " stopped the robot loop");
        }

        // AdvantageKit is publishing our outputs live, where AdvantageScope reads them
        for (final String key :
                List.of(
                        "Superstructure/State",
                        "Drive/Pose",
                        "Vision/Mode",
                        "PosePredictor/Predicted")) {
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
