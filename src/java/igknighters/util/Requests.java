package igknighters.util;

import java.util.function.Consumer;
import org.wpilib.command3.Command;

/**
 * The "request" pattern this project uses wherever a button or an auto asks for something without
 * running a mechanism itself.
 *
 * <p>A request is a command that raises a flag for as long as it runs and lowers it when it stops,
 * however it stops: button released, toggled off, auto step finished, robot disabled. It requires
 * no mechanism, so it never interrupts anything; some other code reads the flag every loop and
 * decides what to do about it.
 *
 * <pre>
 *   controller.rightTrigger().whileTrue(superstructure.requestIntake());   // flag up while held
 *   controller.view().toggleOnTrue(vision.ignore());                       // flag up until pressed again
 *   coroutine.await(superstructure.intakeUntilHolding());                  // flag up until the job is done
 * </pre>
 *
 * Used by {@code Superstructure} (intake, score) and {@code Vision} (ignore the cameras).
 */
public final class Requests {
    private Requests() {}

    /**
     * @param name the command's name in the log, for example "Superstructure.RequestIntake"
     * @param flag called with true when the request starts and false when it ends: {@code want ->
     *     wantIntake = want}
     */
    public static Command hold(String name, Consumer<Boolean> flag) {
        return Command.noRequirements(
                        coroutine -> {
                            flag.accept(true);
                            coroutine.park(); // wait here until something cancels us
                        })
                .whenCanceled(() -> flag.accept(false))
                .whenExited(() -> flag.accept(false))
                .named(name);
    }
}
