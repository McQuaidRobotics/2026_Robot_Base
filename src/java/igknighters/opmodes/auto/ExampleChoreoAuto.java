package igknighters.opmodes.auto;

import static org.wpilib.units.Units.*;

import choreo.commands3.AutoRoutine;
import choreo.commands3.AutoTrajectory;
import igknighters.Robot;
import igknighters.RobotLog;
import igknighters.superstructure.Superstructure;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Autonomous;

/**
 * TEMPLATE auto: score the preload, drive a Choreo path to a game piece while intaking, drive back
 * and score it.
 *
 * <h2>How an auto is built</h2>
 *
 * With Commands v3 there's no auto chooser: <b>each auto is an opmode</b>, and the drive team picks
 * it from the Driver Station's Autonomous list. A Choreo {@link AutoRoutine} already is an opmode,
 * so an auto is a class like this one: {@code extends AutoRoutine}, an {@code @Autonomous} name,
 * and a constructor that sets the routine up. The class is only created when it's picked, so its
 * trajectories load while the robot is still disabled, and everything it sets up ends with it.
 *
 * <p>Two things run side by side for the whole autonomous period:
 *
 * <ol>
 *   <li><b>The superstructure's state machine</b>, exactly as in teleop.
 *   <li><b>The routine</b>: a list of steps, read top to bottom, that plays the part of the driver.
 *       It drives Choreo paths and makes the same requests the driver's buttons make ({@code
 *       intakeUntilHolding}, {@code scoreUntilDone}).
 * </ol>
 *
 * <h2>Writing the routine</h2>
 *
 * {@code co.await(x)} runs x and waits for it; {@code co.awaitAll(a, b)} runs both and waits for
 * both; {@code co.awaitAny(a, b)} stops at the first to finish. It's ordinary Java in between, so
 * {@code if} branches on what happened ("didn't get the piece? go for the next one"). For autos
 * that react to path events (markers set in the Choreo app), see {@link
 * AutoTrajectory#atTime(String)}.
 *
 * <h2>Making a new auto</h2>
 *
 * Draw the paths in Choreo (blue alliance side; they're mirrored on red), save the project into
 * {@code src/main/deploy/choreo/}, then copy this file, rename the class, and change the
 * {@code @Autonomous} name and the trajectory names. No other file needs to know about it.
 */
@Autonomous(name = "Example: Score, Fetch, Score", group = "Choreo")
public class ExampleChoreoAuto extends AutoRoutine {
    public ExampleChoreoAuto(Robot robot) {
        super(robot.autoFactory, "Example: Score, Fetch, Score");
        final Superstructure superstructure = robot.superstructure;

        /*
         * The paths, by their names in the Choreo app. TODO (season): draw these. Until the files
         * exist Choreo raises an alert and each path is empty (the robot doesn't move).
         */
        final AutoTrajectory toGamePiece = trajectory("StartToGamePiece");
        final AutoTrajectory toScore = trajectory("GamePieceToScore");

        // The state machine runs while this auto runs, and starts from IDLE
        active().whileTrue(superstructure.createStateMachine());

        active().onTrue(
                        Command.noRequirements(
                                        co -> {
                                            // 1. Tell the drivetrain where the robot was placed:
                                            // the start of the first path
                                            co.await(toGamePiece.resetOdometry());

                                            // 2. Score the preload
                                            RobotLog.event("Auto: score the preload");
                                            co.await(
                                                    superstructure
                                                            .scoreUntilDone()
                                                            .withTimeout(Seconds.of(3)));

                                            // 3. Drive to the game piece with the intake running,
                                            // until we arrive AND have it
                                            RobotLog.event("Auto: fetch a game piece");
                                            co.awaitAll(
                                                    toGamePiece.cmd(),
                                                    superstructure
                                                            .intakeUntilHolding()
                                                            .withTimeout(Seconds.of(5)));

                                            // 4. Drive back and score it (scoreUntilDone skips
                                            // itself if step 3 came back empty)
                                            RobotLog.event("Auto: drive back and score");
                                            co.await(toScore.cmd());
                                            co.await(
                                                    superstructure
                                                            .scoreUntilDone()
                                                            .withTimeout(Seconds.of(3)));

                                            RobotLog.event("Auto: finished");
                                        })
                                .named("ExampleChoreoAuto"));
    }
}
