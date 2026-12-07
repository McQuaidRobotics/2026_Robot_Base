package igknighters;

import java.net.InetAddress;
import java.net.UnknownHostException;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.framework.RobotBase;
import org.wpilib.util.Alert;
import org.wpilib.util.struct.Struct;

/**
 * Everything about logging, in one place: AdvantageKit, as in 2026. Open the logs (or connect live)
 * with AdvantageScope.
 *
 * <h2>What gets logged</h2>
 *
 * <pre>
 *   .wpilog  (AdvantageKit)  Our outputs (RealOutputs/...), plus what AdvantageKit records by itself:
 *                            Driver Station and joysticks, battery, brownouts, CAN faults, loop
 *                            times, and the console. Written on the robot only (USB stick if
 *                            plugged in); live over NetworkTables both on the robot and in sim.
 *   .hoot    (CTRE)          Every signal of every CTRE device at full rate. Phoenix writes it by
 *                            itself; we never log motor signals by hand.
 * </pre>
 *
 * <h2>How to log something</h2>
 *
 * <pre>
 *   private final RobotLog.Table table = RobotLog.table("Mechanism1");   // once, as a field
 *   table.log("Position (deg)", angle.in(Degrees));                      // every loop
 *   RobotLog.event("Mechanism1 hit its soft limit");                     // when something happens
 * </pre>
 *
 * That's {@code Logger.recordOutput("Mechanism1/Position (deg)", ...)} underneath; calling Logger
 * directly works too. Only log from the main robot loop (commands, periodics), never from another
 * thread such as CTRE's odometry thread: AdvantageKit isn't thread-safe.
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

    /** Stays up on the dashboard while any hardware is turned off (see Constants.HARDWARE) */
    private static final Alert hardwareOffAlert = new Alert("Robot", "", Alert.Level.HIGH);

    /**
     * Starts AdvantageKit. Call once, first thing in the Robot constructor.
     *
     * @param hardwareOff what's turned off in Constants.HARDWARE ("" for nothing): shown as an
     *     alert, and recorded in the log so a log from a robot with a piece turned off says so
     */
    public static void start(String hardwareOff) {
        Logger.recordMetadata("RobotIdentity", RobotIdentity.get().name());
        Logger.recordMetadata("RobotSerial", org.wpilib.system.RobotController.getSerialNumber());
        Logger.recordMetadata("HardwareOff", hardwareOff.isEmpty() ? "none" : hardwareOff);
        hardwareOffAlert.setText("Running WITHOUT: " + hardwareOff + " (Constants.HARDWARE)");
        hardwareOffAlert.set(!hardwareOff.isEmpty());
        if (!hardwareOff.isEmpty()) {
            event("Running WITHOUT: " + hardwareOff);
        }

        // Which code is this? (shows in AdvantageScope's Metadata tab)
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });
        try {
            Logger.recordMetadata("Hostname", InetAddress.getLocalHost().getHostName());
        } catch (UnknownHostException e) {
            Logger.recordMetadata("Hostname", "Unknown");
        }

        if (RobotBase.isReal()) {
            Logger.addDataReceiver(new WPILOGWriter()); // log file (USB stick if plugged in)
        }
        Logger.addDataReceiver(new NT4Publisher()); // live, for AdvantageScope
        Logger.start();
    }

    /** A table to log into. Each mechanism keeps one as a field, named like its class. */
    public static Table table(String name) {
        return new Table(name + "/");
    }

    /**
     * Something that happened once (a state change, an auto step). Printed, and AdvantageKit puts
     * the console in the log with the time of each line. Not for values that change every loop.
     */
    public static void event(String message) {
        System.out.println(message);
    }

    /** Logs under one prefix ("Superstructure/State"). See the class comment. */
    public static final class Table {
        private final String prefix;

        private Table(String prefix) {
            this.prefix = prefix;
        }

        public Table getTable(String name) {
            return new Table(prefix + name + "/");
        }

        public void log(String key, double value) {
            Logger.recordOutput(prefix + key, value);
        }

        public void log(String key, long value) {
            Logger.recordOutput(prefix + key, value);
        }

        public void log(String key, boolean value) {
            Logger.recordOutput(prefix + key, value);
        }

        public void log(String key, String value) {
            Logger.recordOutput(prefix + key, value);
        }

        /** Poses, speeds, ...: anything with a {@code .struct}, so AdvantageScope can draw it */
        public <T> void log(String key, T value, Struct<T> struct) {
            Logger.recordOutput(prefix + key, struct, value);
        }

        @SafeVarargs
        public final <T> void log(String key, Struct<T> struct, T... values) {
            Logger.recordOutput(prefix + key, struct, values);
        }

        public void log(String key, LoggedMechanism2d drawing) {
            Logger.recordOutput(prefix + key, drawing);
        }
    }
}
