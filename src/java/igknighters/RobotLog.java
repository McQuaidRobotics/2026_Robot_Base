package igknighters;

import java.net.InetAddress;
import java.net.UnknownHostException;
import java.util.Collection;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;
import org.wpilib.framework.RobotBase;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.TunableTable;
import org.wpilib.tunable.Tunables;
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

    public static Field2d field2d() {
        return new Field2d();
    }

    /**
     * Something that happened once (a state change, an auto step). Printed, and AdvantageKit puts
     * the console in the log with the time of each line. Not for values that change every loop.
     */
    public static void event(String message) {
        System.out.println(message);
    }

    private static final Table schedulerTable = table("Scheduler");

    /**
     * Logs the command scheduler: what SmartDashboard's Scheduler widget showed. Call every loop,
     * right after {@code scheduler.run()}.
     *
     * <ul>
     *   <li>Scheduler/Running, Scheduler/Queued: command names. In Glass, drag one out of the
     *       NetworkTables view (AdvantageKit/RealOutputs/Scheduler) to get a list widget.
     *   <li>Scheduler/Loop (ms): how long the scheduler took this loop.
     *   <li>Scheduler/Snapshot: everything else (parents, requirements, time per command), as
     *       WPILib's own protobuf; open it in AdvantageScope.
     * </ul>
     *
     * A command that starts and ends in the same loop never shows up here; see {@link
     * #logCommandEvents}.
     */
    public static void logScheduler(Scheduler scheduler) {
        schedulerTable.log("Running", names(scheduler.getRunningCommands()));
        schedulerTable.log("Queued", names(scheduler.getQueuedCommands()));
        schedulerTable.log("Loop (ms)", scheduler.lastRuntimeMs());
        Logger.recordOutput("Scheduler/Snapshot", Scheduler.proto, scheduler);
    }

    /**
     * Prints each time a command starts, finishes, is interrupted or throws, so the log's console
     * has the whole story, one-loop commands included. Call once.
     */
    public static void logCommandEvents(Scheduler scheduler) {
        scheduler.addEventListener(
                e -> {
                    switch (e) {
                        case SchedulerEvent.Scheduled s ->
                                event("Command started: " + s.command().name());
                        case SchedulerEvent.Completed c ->
                                event("Command finished: " + c.command().name());
                        case SchedulerEvent.Canceled c ->
                                event("Command canceled: " + c.command().name());
                        case SchedulerEvent.Interrupted i ->
                                event(
                                        "Command "
                                                + i.command().name()
                                                + " interrupted by "
                                                + i.interrupter().name());
                        case SchedulerEvent.CompletedWithError c ->
                                event("Command " + c.command().name() + " CRASHED: " + c.error());
                        case SchedulerEvent.ForkFailure f ->
                                event(
                                        "Command "
                                                + f.command().name()
                                                + " couldn't fork: "
                                                + f.failures());
                        default -> {} // Mounted and Yielded happen every loop
                    }
                });
    }

    /**
     * Puts the scheduler on the dashboard as the Scheduler widget, cancel buttons included (what
     * SmartDashboard.putData(CommandScheduler) gave in 2026). In Glass or the sim GUI it's
     * NetworkTables &gt; Tunables &gt; Scheduler. Shows the running commands. Call once.
     */
    public static void showScheduler(Scheduler scheduler) {
        // The same Names/Ids/Cancel layout WPILib's v2 CommandScheduler publishes for the widget
        final TunableConfig readOnly =
                TunableConfig.of(TunableOption.IMMUTABLE, TunableOption.ALWAYS_GET);
        final long[] none = {};
        Tunables.publish(
                "Scheduler",
                new ComplexTunable() {
                    @Override
                    public String getTunableType() {
                        return "Scheduler";
                    }

                    @Override
                    public void publishTunable(TunableTable table) {
                        table.publish(
                                "Names",
                                Tunable.createConfig(
                                        () -> names(scheduler.getRunningCommands()),
                                        null,
                                        String[].class,
                                        readOnly));
                        table.publish(
                                "Ids",
                                Tunable.createConfig(
                                        () -> ids(scheduler, scheduler.getRunningCommands()),
                                        null,
                                        long[].class,
                                        readOnly));
                        table.publish(
                                "Cancel",
                                Tunable.createConfig(
                                        () -> none,
                                        toCancel -> {
                                            final var running = scheduler.getRunningCommands();
                                            for (final long id : toCancel) {
                                                for (final Command command : running) {
                                                    if (scheduler.runId(command) == id) {
                                                        event(
                                                                "Canceled from the dashboard: "
                                                                        + command.name());
                                                        scheduler.cancel(command);
                                                    }
                                                }
                                            }
                                        },
                                        long[].class,
                                        TunableConfig.of(
                                                TunableOption.ROBUST, TunableOption.ALWAYS_GET)));
                    }
                });
    }

    private static long[] ids(Scheduler scheduler, Collection<Command> commands) {
        return commands.stream().mapToLong(scheduler::runId).toArray();
    }

    private static String[] names(Collection<Command> commands) {
        return commands.stream().map(Command::name).toArray(String[]::new);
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

        public void log(String key, String[] values) {
            Logger.recordOutput(prefix + key, values);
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
