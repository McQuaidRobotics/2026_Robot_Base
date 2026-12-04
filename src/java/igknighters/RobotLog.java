package igknighters;

import com.ctre.phoenix6.CANBus;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/**
 * Everything about logging, in one place. It replaces 2026's AdvantageKit + Monologue + Log setup:
 * WPILib 2027's Telemetry both shows a value live and saves it to the log.
 *
 * <h2>The two log files the robot writes</h2>
 *
 * <pre>
 *   .wpilog  (WPILib)   Everything published to NetworkTables, plus the Driver Station state.
 *                       This is where OUR numbers go: states, targets, poses, Limelights.
 *   .hoot    (CTRE)     Every signal of every CTRE device at full rate. Phoenix writes it by
 *                       itself; we never log motor signals by hand.
 * </pre>
 *
 * Open either in AdvantageScope.
 *
 * <h2>How to log something</h2>
 *
 * <pre>
 *   private final TelemetryTable table = RobotLog.table("Mechanism1");   // once, as a field
 *   table.log("Position (deg)", angle.in(Degrees));                      // every loop
 *   RobotLog.event("Mechanism1 hit its soft limit");                     // when something happens
 * </pre>
 *
 * <h2>Rules of thumb</h2>
 *
 * <ul>
 *   <li>Log what the code <b>decided</b> (state, target, "at target", "has game piece"). The hoot
 *       file already has what the motors <b>did</b>.
 *   <li>Put the unit in the name: "Position (deg)", "Height (m)".
 *   <li>One table per mechanism, named like its class.
 *   <li>Don't build strings every loop ({@code "x=" + x}). Log the number.
 * </ul>
 */
public final class RobotLog {
    private RobotLog() {}

    private static final TelemetryTable systemStats = Telemetry.getTable("SystemStats");
    private static final TelemetryTable canStats = systemStats.getTable("CANBus");
    private static final TelemetryTable robot = Telemetry.getTable("Robot");

    /** The CAN bus whose health is logged under SystemStats/CANBus */
    private static final CANBus canBus = Constants.CAN.MECHANISM_BUS;

    /** Reading the bus status isn't free, so do it every 5th loop (10 times a second) */
    private static final int CAN_STATUS_EVERY_N_LOOPS = 5;

    private static int loopCount = 0;

    /** Starts the log files. Call once, first thing in the Robot constructor. */
    public static void start() {
        // On the robot: a USB stick if one is plugged in, otherwise internal storage.
        // In the simulator: this project's logs/ folder.
        DataLogManager.start();
        DataLogManager.logNetworkTables(true);
        DriverStation.startDataLog(DataLogManager.getLog());
        event("Robot code started");
    }

    /** A table to log into. Each mechanism keeps one as a field, named like its class. */
    public static TelemetryTable table(String name) {
        return Telemetry.getTable(name);
    }

    /**
     * Writes a line into the log (and the console). For things that happen once, not every loop.
     */
    public static void event(String message) {
        DataLogManager.log(message);
    }

    /** Logs the robot-wide numbers. Robot.robotPeriodic calls this once per loop, last. */
    public static void periodic(double loopTimeMs) {
        robot.log("LoopTimeMs", loopTimeMs);
        robot.log("MatchTime (s)", MatchState.getMatchTime());

        systemStats.log("BatteryVoltage", RobotController.getBatteryVoltage());
        systemStats.log("BrownedOut", RobotController.isBrownedOut());

        if (loopCount++ % CAN_STATUS_EVERY_N_LOOPS == 0) {
            final var status = canBus.getStatus();
            canStats.log("Utilization", (double) status.BusUtilization); // 0 to 1
            canStats.log("OffCount", status.BusOffCount);
            canStats.log("ReceiveErrorCount", status.REC);
            canStats.log("TransmitErrorCount", status.TEC);
        }
    }
}
