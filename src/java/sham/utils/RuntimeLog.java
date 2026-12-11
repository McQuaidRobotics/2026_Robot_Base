package sham.utils;

import org.wpilib.epilogue.logging.EpilogueBackend;
import org.wpilib.epilogue.logging.NTEpilogueBackend;
import org.wpilib.hardware.hal.DriverStationJNI;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;

public class RuntimeLog {
    private static final StringPublisher entry;
    private static final EpilogueBackend diagnostics;

    static {
        // we need to make sure we never log network tables through the implicit wpilib logger
        entry = NetworkTableInstance.getDefault().getStringTopic("/Sham/Runtime").publish();
        debug("Sham Runtime Logger Initialized");
        diagnostics = new NTEpilogueBackend(NetworkTableInstance.getDefault()).getNested("/Sham");
        debug("Sham Diagnostics Logger Initialized");
    }

    public static void debug(String debug) {
        entry.set("[SHAM] (DEBUG) " + debug);
    }

    public static void info(String info) {
        entry.set("[SHAM] (INFO) " + info);
        System.out.println("[SHAM] " + info);
    }

    public static void warn(String warning) {
        entry.set("[SHAM] (WARNING) " + warning);
        DriverStationJNI.sendError(false, 1, false, "[SHAM] " + warning, "", "", true);
    }

    public static void error(String error) {
        entry.set("[SHAM] (ERROR) " + error);
        DriverStationJNI.sendError(true, 1, false, "[SHAM] " + error, "", "", true);
    }

    public static EpilogueBackend loggerFor(String subPath) {
        return diagnostics.getNested(subPath);
    }
}
