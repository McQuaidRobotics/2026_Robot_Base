package igknighters;

import static org.junit.jupiter.api.Assertions.*;

import igknighters.superstructure.Superstructure.State;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Starts the whole robot in simulation, then picks and enables every opmode the Driver Station
 * would list, for a few seconds each. Fails if one is missing or anything throws.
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
                                        "SysId Drivetrain")),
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
            if (opMode.getKey().startsWith("Example")) {
                // The sim starts with a preload, and the auto's first step scores it
                assertTrue(seen.contains(State.SCORING), "auto never scored: " + seen);
            }

            assertNull(crash.get(), () -> opMode.getKey() + " crashed: " + crash.get());
            assertTrue(loop.isAlive(), opMode.getKey() + " stopped the robot loop");
        }

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimHooks.stepTiming(0.1);
        robot.endCompetition();
    }
}
