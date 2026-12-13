package igknighters.subsystems.led;

import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.AddressableLEDBufferView;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import igknighters.Robot;
import igknighters.constants.LEDSuppliers;
import igknighters.constants.RobotConsts.BufferViewConfig;
import igknighters.subsystems.led.driver.PWMDriver;
import igknighters.util.log.Log;
import java.util.HashMap;
import java.util.Map;
import wpilibExt.Tracer;

public class Led extends SubsystemBase {

    public final PWMDriver pwm1;
    private AddressableLEDBuffer buffer;
    public Map<String, BufferViewObject> bufferViewMap = new HashMap<String, BufferViewObject>();

    // The AddresableLEDBufferView is combined with the pattern so that in the period function the
    // pattern can be easily applied to the buffer view.
    public record BufferViewObject(AddressableLEDBufferView bufferView, LEDPattern pattern) {}

    public Led(int length) {
        pwm1 = new PWMDriver(0, length);
        buffer = new AddressableLEDBuffer(pwm1.length);
        pwm1.applyBuffer(buffer);
        configureBufferViews();
        startingPatterns();
    }

    // Creates an AddressableLEDBufferView, and attaches it to a name and pattern to make it easier
    // to access and use.
    public void createBufferView(String name, int start, int end, boolean reversed) {
        AddressableLEDBufferView newBuffer = buffer.createView(start, end);
        bufferViewMap.put(name, new BufferViewObject(newBuffer, LEDPattern.kOff));
    }
    ;

    public void applyPatternToView(LEDPattern pattern, String name) {
        BufferViewObject bufferViewObject = bufferViewMap.get(name);
        if (bufferViewObject != null) {
            bufferViewMap.put(name, new BufferViewObject(bufferViewObject.bufferView, pattern));
            System.out.println("1");
        } else {
            // add some logging or something if no view that matches name
            System.err.println("girrrrrr no name for bufferview");
        }
    }

    // automatically creates BufferViews using robot consts
    private void configureBufferViews() {
        System.out.println("5");
        for (BufferViewConfig bufferViewConfig : Robot.consts.LED().bufferViewConstants()) {
            System.out.println("2");
            createBufferView(
                    bufferViewConfig.name(),
                    bufferViewConfig.start(),
                    bufferViewConfig.end(),
                    bufferViewConfig.reversed());
        }
    }

    // just a function where you can put your starting patterns
    private void startingPatterns() {
        applyPatternToView(
                LedUtil.custom(
                        LEDSuppliers.INSTANCE.Y(),
                        LedUtil.makeRainbow(125, 255),
                        LedUtil.makeRainbow(255, 255)),
                "First");
        
    }

    // unused
    public void animate(AddressableLEDBuffer buffer) {
        if (!Robot.consts.disableAllLogs()) {
            Log.log("ROBOT/Subsystems/LED/Animate", true);
        }
        pwm1.applyBuffer(buffer);
    }

    @Override
    public void periodic() {
        if (!Robot.consts.disableAllLogs()) {
            Log.log("ROBOT/Subsystems/LED/Periodic", true);
        }
        Tracer.startTrace("LedPeriodic");
        pwm1.periodic();
        // If a pattern isn't animated, all you need to do is apply it to the buffer once and apply
        // said buffer every cycle.
        // If a pattern is animated, it needs to be applied to the buffer every 20 ms, hence the for
        // loop below.
        // Patterns are stateless. Every time an animated pattern is applied to a buffer, it runs a
        // function that determines how the leds should look using the time or suppliers.
        for (BufferViewObject bufferviewObject : bufferViewMap.values()) {
            bufferviewObject.pattern.applyTo(bufferviewObject.bufferView);
        }
        pwm1.applyBuffer(buffer);
        Tracer.endTrace();
    }
}
