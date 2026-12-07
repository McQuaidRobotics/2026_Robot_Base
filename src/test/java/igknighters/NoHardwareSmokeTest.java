package igknighters;

import org.junit.jupiter.api.Test;

/**
 * The same check as OpModeSmokeTest, with every piece of hardware turned off (Constants.HARDWARE):
 * the way the robot runs while mechanisms are being prototyped.
 */
class NoHardwareSmokeTest {
    @Test
    void everyOpModeEnablesWithNoHardware() throws Exception {
        OpModeSmokeTest.runEveryOpMode(Constants.Hardware.NONE);
    }
}
