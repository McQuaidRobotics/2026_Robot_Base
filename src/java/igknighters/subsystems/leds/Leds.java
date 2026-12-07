package igknighters.subsystems.leds;

import igknighters.Constants;
import igknighters.RobotLog;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.hardware.led.AddressableLEDBufferView;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Color;

/**
 * The LED strip: one strip on one port, split into two halves that work independently.
 *
 * <pre>
 *   top     ──▶  vision        (what the Limelights are doing)
 *   bottom  ──▶  superstructure (what the mechanisms are doing)
 * </pre>
 *
 * Each half is its own {@link Segment}, a Commands v3 {@link Mechanism}. So each half has its own
 * default command, a flash on one half never interrupts the other, and either one could run its own
 * StateMachine if it ever needs timing of its own (an endgame countdown, say). What each half shows
 * is set up in Robot.java; this file only knows how to paint.
 *
 * <p>Both halves paint into one shared buffer, which goes out to the strip once per loop. Works in
 * the simulator too: the sim GUI shows the strip (Addressable LEDs window).
 *
 * <p>A second physical strip on another port would be a second {@link AddressableLED} with {@code
 * setStart(...)} past the first, since SystemCore shares one 1024-LED buffer across ports.
 */
public class Leds {
    private final AddressableLED strip = new AddressableLED(Constants.LEDs.PORT);
    private final AddressableLEDBuffer buffer =
            new AddressableLEDBuffer(Constants.LEDs.BOTTOM_LENGTH + Constants.LEDs.TOP_LENGTH);

    /** The bottom half: first on the wire */
    public final Segment bottom =
            new Segment("Bottom", buffer.createView(0, Constants.LEDs.BOTTOM_LENGTH - 1));

    /**
     * The top half: after the bottom on the wire. TODO: add .reversed() if it runs the other way (a
     * pattern that moves should move the same direction on both halves).
     */
    public final Segment top =
            new Segment(
                    "Top", buffer.createView(Constants.LEDs.BOTTOM_LENGTH, buffer.getLength() - 1));

    public Leds() {
        strip.setLength(buffer.getLength());
        // One write per loop, of whatever both halves painted
        Scheduler.getDefault().addPeriodic(() -> strip.setData(buffer));
    }

    /** Solid in our alliance's color (gray until the alliance is known) */
    public static LEDPattern allianceColor() {
        return MatchState.getAlliance()
                .map(
                        alliance ->
                                LEDPattern.solid(alliance == Alliance.RED ? Color.RED : Color.BLUE))
                .orElse(LEDPattern.solid(Color.GRAY));
    }

    /** One half of the strip */
    public static class Segment implements Mechanism {
        private final String name;
        private final AddressableLEDBufferView view;
        private final RobotLog.Table table;

        Segment(String name, AddressableLEDBufferView view) {
            this.name = name;
            this.view = view;
            this.table = RobotLog.table("Leds").getTable(name);
            Scheduler.getDefault().addPeriodic(this::periodic);
        }

        /** LEDs should work while disabled too (alliance color, a camera that's unplugged) */
        @Override
        public boolean controllableDuringDisabled() {
            return true;
        }

        /** Shows a pattern, chosen again every loop. Never ends. Meant as the default command. */
        public Command show(Supplier<LEDPattern> pattern) {
            return runRepeatedly(() -> pattern.get().applyTo(view)).named("Leds." + name + ".Show");
        }

        /** Shows one pattern for a while, then gives the half back to its default command */
        public Command flash(LEDPattern pattern, Time time) {
            return runRepeatedly(() -> pattern.applyTo(view))
                    .named("Leds." + name + ".Flash")
                    .withTimeout(time);
        }

        /** LOGGING: what's on this half, by command name ("Leds.Bottom.Flash") */
        private void periodic() {
            final var running = getRunningCommands();
            table.log("Command", running.isEmpty() ? "none" : running.get(0).name());
        }
    }
}
