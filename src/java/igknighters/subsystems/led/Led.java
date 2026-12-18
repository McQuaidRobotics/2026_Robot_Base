package igknighters.subsystems.led;

import igknighters.Robot;
import igknighters.subsystems.led.driver.PWMDriver;
import igknighters.util.log.Log;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.led.AddressableLEDBuffer;

public class Led implements Mechanism {

    public final PWMDriver pwm1;

    public Led(int length, int numberOfStrips) {
        pwm1 = new PWMDriver(0, length, numberOfStrips, 60);
    }

    public void animate(AddressableLEDBuffer buffer) {
        if (!Robot.consts.disableAllLogs()) {
            Log.log("ROBOT/Subsystems/LED/Animate", true);
        }
        pwm1.applyBuffer(buffer);
    }

    public void periodic() {
        if (!Robot.consts.disableAllLogs()) {
            Log.log("ROBOT/Subsystems/LED/Periodic", true);
        }
        pwm1.periodic();
    }
}
