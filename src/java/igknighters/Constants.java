package igknighters;

import com.ctre.phoenix6.CANBus;

/**
 * The robot's "wiring sheet": every CAN ID, port and network name, in one file.
 *
 * <ul>
 *   <li><b>Here:</b> anything you'd need to know to wire or re-wire the robot: CAN IDs, CAN bus
 *       names, DIO ports, controller ports, Limelight names.
 *   <li><b>Not here:</b> tuning (gains, gear ratios, setpoints, speeds). Those live in the
 *       mechanism's own file, next to the code that uses them.
 *   <li><b>Not here either:</b> the swerve drive's IDs. Tuner X generates those into {@code
 *       generated/}, one file per robot; don't copy them.
 * </ul>
 */
public final class Constants {
    private Constants() {}

    /**
     * Which hardware is plugged in. Turn a piece off to run the whole robot code without it, for
     * prototyping one mechanism while the rest isn't built (or the swerve is on the bench).
     *
     * <p>A piece that's off creates no devices and pretends: the drivetrain stands still and drives
     * Choreo paths perfectly, Mechanism1 is always at its target, Mechanism2 gets a piece when told
     * to intake and loses it when told to eject. Anything off raises a red alert on the dashboard
     * and is written in the log's metadata, so it can't be left off by accident unnoticed.
     */
    public static final Hardware HARDWARE = Hardware.ALL; // e.g. new Hardware(false, true, true)

    /** One switch per piece of hardware. TODO: one per real mechanism, as they're built. */
    public record Hardware(boolean drivetrain, boolean mechanism1, boolean mechanism2) {
        public static final Hardware ALL = new Hardware(true, true, true);
        public static final Hardware NONE = new Hardware(false, false, false);

        /** What's turned off, for the alert and the log: "drivetrain, mechanism1", or "" */
        public String off() {
            final var off = new java.util.ArrayList<String>();
            if (!drivetrain) off.add("drivetrain");
            if (!mechanism1) off.add("mechanism1");
            if (!mechanism2) off.add("mechanism2");
            return String.join(", ", off);
        }
    }

    /** Driver Station USB ports (the order of the controllers on the Driver Station's USB tab) */
    public static final class Controllers {
        private Controllers() {}

        public static final int DRIVER_PORT = 0;
        // public static final int OPERATOR_PORT = 1;   // TODO: add when there's a second
        // controller
    }

    /** CAN buses and IDs. An ID must be unique among devices of the same type on the same bus. */
    public static final class CAN {
        private CAN() {}

        /**
         * The bus the mechanisms are on. {@code new CANBus()} is the controller's built-in bus. For
         * a CANivore, name it: {@code new CANBus("canivore")}. The swerve drive's bus is separate:
         * {@code kCANBus} in each robot's file in generated/.
         */
        public static final CANBus MECHANISM_BUS = new CANBus();

        /* The swerve drive uses 1-12 and the Pigeon 31 (first bot; see generated/). Mechanisms start at 20. */

        /** TODO: rename with the mechanism (for example ARM_MOTOR) */
        public static final int MECHANISM_1_MOTOR = 20;

        /** TODO: rename with the mechanism (for example INTAKE_MOTOR) */
        public static final int MECHANISM_2_MOTOR = 21;
    }

    /**
     * Digital inputs and outputs: SystemCore's Smart I/O ports. The LED strip uses one of these
     * ports too (Constants.LEDs.PORT), so each port number may appear only once across both.
     */
    public static final class DIO {
        private DIO() {}

        /** Beam break that sees a game piece inside Mechanism 2 */
        public static final int MECHANISM_2_BEAM_BREAK = 0;
    }

    /**
     * The LED strip: one strip, chained, on one Smart I/O port, split in two halves (see Leds).
     * TODO: real port and counts. Counted from the end the wire plugs into.
     */
    public static final class LEDs {
        private LEDs() {}

        /** A Smart I/O port. Not one the DIO class uses: they share the same ports. */
        public static final int PORT = 1;

        /** LEDs in the bottom half, which comes first on the wire */
        public static final int BOTTOM_LENGTH = 30;

        /** LEDs in the top half, after the bottom on the wire */
        public static final int TOP_LENGTH = 30;
    }

    /** The Limelights */
    public static final class Vision {
        private Vision() {}

        /**
         * Each camera's hostname (its web page, Settings › Hostname). These are the 2026 robot's
         * four. Each camera's mounting position comes from its own web page (Settings › Camera Pose
         * in Robot Space), as in 2026. Add or remove names here; nothing else changes.
         */
        public static final String[] CAMERAS = {
            "limelight", "limelight-intake", "limelight-back", "limelight-left",
        };

        /**
         * The only AprilTags the cameras may use to work out where the robot is. Empty = all of
         * them. TODO (season): fill in once the field's tag layout is known.
         */
        public static final int[] TAG_IDS = {};
    }

    /**
     * The field, for the vision filters. TODO: replace with the 2027 field once the game is
     * released (these are the 2026 numbers).
     */
    public static final class Field {
        private Field() {}

        public static final double LENGTH_METERS = 16.54;
        public static final double WIDTH_METERS = 8.07;
    }
}
