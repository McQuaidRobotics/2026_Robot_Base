package igknighters.commands.teleop;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;
import org.wpilib.command2.Command;
import igknighters.Robot;
import igknighters.controllers.DriverController;
import igknighters.subsystems.swerve.Swerve;
import igknighters.subsystems.swerve.swerveconstants.ControllerConstants;
import igknighters.util.TunableValues;
import igknighters.util.TunableValues.TunableDouble;
import igknighters.util.log.Log;
import java.util.function.DoubleSupplier;
import monologue.ProceduralStructGenerator;

public class TeleopSwerveBaseCmd extends Command {
    protected final Swerve swerve;

    private final DoubleSupplier rawTranslationXSup;
    private final DoubleSupplier rawTranslationYSup;
    private final DoubleSupplier rawRotationXSup;
    private final DoubleSupplier rawRotationYSup;

    private final TunableDouble translationMod;
    private final TunableDouble rotationMod;
    private static final boolean demo = false;

    public TeleopSwerveBaseCmd(Swerve swerve, DriverController controller) {
        this.swerve = swerve;

        this.rawTranslationXSup = controller.leftStickX();
        this.rawTranslationYSup = controller.leftStickY();
        this.rawRotationXSup = controller.rightStickX();
        this.rawRotationYSup = controller.rightStickY();

        if (demo) { //
            translationMod = TunableValues.getDouble("DemoSwerveTranslationModifier", 0.8);
            rotationMod = TunableValues.getDouble("DemoSwerveRotationalModifier", 0.8);
        } else {
            translationMod = null;
            rotationMod = null;
        }
    }

    private double solveJoystickDiagonalDelta(double x, double y) {
        double absX = Math.abs(x);
        double absY = Math.abs(y);
        double diffPercent = 1.0 - (Math.abs(absX - absY) / Math.max(absX, absY));
        double out = Math.max(Math.hypot(x, y) - (0.12 * diffPercent), 0.0);
        if (!Double.isFinite(out)) return 0.0;
        return out;
    }

    protected Translation2d translationStick() {
        double rawX = rawTranslationXSup.getAsDouble();
        double rawY = rawTranslationYSup.getAsDouble();
        double angle = Math.atan2(rawY, rawX);
        double rawMagnitude = solveJoystickDiagonalDelta(rawX, rawY);
        rawMagnitude = Math.clamp(rawMagnitude, -1, 1);
        double magnitude =
                ControllerConstants.TELEOP_TRANSLATION_AXIS_CURVE.lerpKeepSign(rawMagnitude);
        if (demo) magnitude *= translationMod.value();
        double processedX = magnitude * Math.cos(angle);
        double processedY = magnitude * Math.sin(angle);
        if (Robot.isBlue()) {

            if (!Robot.consts.disableAllLogs()) {
                Log.log("ROBOT/TeleopSwerveBaseCmd", "Blue Alliance - No Inversion");
            }
            return new Translation2d(processedY, -processedX);
        } else {

            if (!Robot.consts.disableAllLogs()) {
                Log.log("ROBOT/TeleopSwerveBaseCmd", "Red Alliance - Inversion");
            }
            return new Translation2d(processedY, -processedX);
        }
    }

    protected Translation2d rotationStick() {
        double rawX = rawRotationXSup.getAsDouble();
        double rawY = rawRotationYSup.getAsDouble();
        double angle = Math.atan2(rawY, rawX);
        double rawMagnitude = Math.hypot(rawX, rawY);
        rawMagnitude = Math.clamp(rawMagnitude, -1, 1);
        double magnitude =
                ControllerConstants.TELEOP_ROTATION_AXIS_CURVE.lerpKeepSign(rawMagnitude);
        if (demo) magnitude *= rotationMod.value();
        double processedX = magnitude * Math.cos(angle);
        double processedY = magnitude * Math.sin(angle);
        return new Translation2d(processedX, processedY);
    }

    @Override
    public void execute() {
        summarize();
    }

    @Override
    public void end(boolean interrupted) {
        if (!Robot.consts.disableAllLogs()) {
            Log.log("ROBOT/Commands/Teleop/teleopCommand", "ENDED");
        }
    }

    protected record TeleopSwerveCommandSummary(
            double rawTranslationX,
            double translationX,
            double rawTranslationY,
            double translationY,
            double rawRotationX,
            double rotationX,
            double rawRotationY,
            double rotationY)
            implements StructSerializable {
        public static final Struct<TeleopSwerveCommandSummary> struct =
                ProceduralStructGenerator.genRecord(TeleopSwerveCommandSummary.class);

        public static final TeleopSwerveCommandSummary kZero =
                new TeleopSwerveCommandSummary(0, 0, 0, 0, 0, 0, 0, 0);
    }

    protected TeleopSwerveCommandSummary summarize() {
        final Translation2d translation = translationStick();
        final Translation2d rotation = rotationStick();
        // return new TeleopSwerveCommandSummary(
        //         rawTranslationXSup.getAsDouble(),
        //         translation.getX(),
        //         rawTranslationYSup.getAsDouble(),
        //         translation.getY(),
        //         rawRotationXSup.getAsDouble(),
        //         rotation.getX(),
        //         rawRotationYSup.getAsDouble(),
        //         rotation.getY());
        if (!Robot.consts.disableAllLogs()) {
            Log.log("ROBOT/Commands/teleop/rawTranslationX", rawTranslationXSup.getAsDouble());
            Log.log("ROBOT/Commands/teleop/translationX", translation.getX());
            Log.log("ROBOT/Commands/teleop/rawTranslationY", rawTranslationYSup.getAsDouble());
            Log.log("ROBOT/Commands/teleop/translationY", translation.getY());
            Log.log("ROBOT/Commands/teleop/rawRotationX", rawRotationXSup.getAsDouble());
            Log.log("ROBOT/Commands/teleop/rotationX", rotation.getX());
            Log.log("ROBOT/Commands/teleop/rawRotationY", rawRotationYSup.getAsDouble());
            Log.log("ROBOT/Commands/teleop/rotationY", rotation.getY());
        }
        return null;
    }
}
