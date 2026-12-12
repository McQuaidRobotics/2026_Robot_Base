package igknighters.commands;

import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import igknighters.subsystems.led.Led;

public class LEDCommands {

    public record LEDSection(int index, int offset, LEDPattern pattern, int length, String name) {}

    // Internal record to cache our pre-calculated views

    /**
     * public static Command testCommand1(Led led) { return Commands.runOnce( () -> {
     * led.createBufferView("78", 0, 20, false); }); }*
     */
    public static Command applyLedPatternToViewCommand(
            Led led, LEDPattern pattern, String bufferViewName) {
        return Commands.runOnce(
                () -> {
                    led.applyPatternToView(pattern, bufferViewName);
                });
    }
}
