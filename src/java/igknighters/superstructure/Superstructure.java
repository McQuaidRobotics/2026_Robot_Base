package igknighters.superstructure;

import static org.wpilib.units.Units.*;

import igknighters.Constants;
import igknighters.RobotLog;
import igknighters.subsystems.mechanism1.Mechanism1;
import igknighters.subsystems.mechanism2.Mechanism2;
import igknighters.util.Requests;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.util.Color8Bit;

/**
 * Every mechanism except the drivetrain, run together by one state machine.
 *
 * <pre>
 *   IDLE      ──intake requested (no piece)──▶ INTAKING
 *   IDLE      ──a piece shows up─────────────▶ HOLDING   (a preload)
 *   INTAKING  ──piece is in──────────────────▶ HOLDING
 *   INTAKING  ──intake request ends──────────▶ IDLE
 *   HOLDING   ──score requested, and in place▶ SCORING
 *   HOLDING   ──piece fell out───────────────▶ IDLE
 *   SCORING   ──piece is out─────────────────▶ IDLE
 * </pre>
 *
 * <h2>How the pieces fit</h2>
 *
 * <pre>
 *   Driver's buttons (DriveTeleop) ─┐
 *                                   ├─▶ REQUESTS ─▶ STATE MACHINE ─▶ mechanism commands ─▶ motors
 *   Auto routine (ExampleChoreoAuto)┘   "I want       "what the         Mechanism1.goTo(...)
 *                                        to intake"    robot does"      Mechanism2.intake()
 * </pre>
 *
 * <ul>
 *   <li><b>Requests</b> are what someone wants: {@link #requestIntake()}, {@link #requestScore()}.
 *       Teleop binds them to buttons; autos call them in a sequence. Nothing else ever tells a
 *       mechanism what to do, so teleop and auto can't behave differently.
 *   <li><b>A state</b> is one command that tells <i>every</i> mechanism what to do. While the robot
 *       is in a state, that command runs.
 *   <li><b>A transition</b> says when to leave a state. {@code when(condition)} fires the moment
 *       the condition <i>becomes</i> true; {@code whenComplete()} fires when the state's command
 *       finishes by itself.
 * </ul>
 *
 * <h2>Adding a state (the season's most common change)</h2>
 *
 * <ol>
 *   <li>Add its name to {@link State}.
 *   <li>In {@link #createStateMachine()}: add the state (one command covering every mechanism), its
 *       transitions in and out, and its {@code onEnter(() -> enter(State.X))} line.
 *   <li>If a person or an auto triggers it, add a request (copy {@link #requestScore()}) and a
 *       button in {@code DriveTeleop}.
 *   <li>Give it a color in the drawing ({@code STATE_COLORS}), and update the diagram above.
 *   <li>Try it in the simulator before the robot.
 * </ol>
 *
 * <h2>Adding a mechanism</h2>
 *
 * <ol>
 *   <li>Copy {@code Mechanism1} (positions) or {@code Mechanism2} (spins), keeping its "turned off"
 *       handling: a null motor, guarded writes, readings that report instant success.
 *   <li>Its IDs in {@code Constants}, and a switch for it in {@code Constants.Hardware}.
 *   <li>A field here, created in the constructor from that switch, and a line in every state.
 *   <li>Its physics in {@code SuperstructureSim}.
 * </ol>
 *
 * <h2>Rules between mechanisms</h2>
 *
 * When two mechanisms can collide, the rule goes here, not in either mechanism: wrap the targets in
 * a "safe" function that every state uses, for example {@code safeAngle(target)} that keeps the arm
 * up while the elevator is low.
 */
public class Superstructure {
    /** What the robot is doing. Logged as "Superstructure/State". */
    public enum State {
        IDLE,
        INTAKING,
        HOLDING,
        SCORING
    }

    /* The mechanisms. TODO: rename with the real robot; add more here as they're built. */
    public final Mechanism1 mechanism1;
    public final Mechanism2 mechanism2;

    private State state = State.IDLE;

    /* What's being asked for right now. Only the request commands below change these. */
    private boolean wantIntake = false;
    private boolean wantScore = false;

    private final RobotLog.Table table = RobotLog.table("Superstructure");

    /**
     * @param hardware which mechanisms are plugged in ({@code Constants.HARDWARE})
     */
    public Superstructure(Constants.Hardware hardware) {
        mechanism1 = new Mechanism1(hardware.mechanism1());
        mechanism2 = new Mechanism2(hardware.mechanism2());

        // This class isn't a Mechanism (it has no motor of its own), so it registers its own
        // periodic for logging, the same way the mechanisms do.
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /* ------------------------------------------------------------------------------------ */
    /* Readings                                                                              */
    /* ------------------------------------------------------------------------------------ */

    public State getState() {
        return state;
    }

    public boolean hasGamePiece() {
        return mechanism2.hasGamePiece();
    }

    /**
     * @return true when the piece is where it has to be to score
     */
    public boolean readyToScore() {
        return state == State.HOLDING && mechanism1.isAt(Mechanism1.SCORE);
    }

    /* ------------------------------------------------------------------------------------ */
    /* Requests: the only inputs to the state machine                                        */
    /* ------------------------------------------------------------------------------------ */

    /*
     * Each request holds its flag up for as long as its command runs, and takes it down when the
     * command stops (see util/Requests). The state machine only ever reads the flags.
     */

    /** Asks to pick up a game piece, for as long as the command runs (hold the button). */
    public Command requestIntake() {
        return Requests.hold("Superstructure.RequestIntake", want -> wantIntake = want);
    }

    /** Asks to score, for as long as the command runs. Scoring starts once the robot is ready. */
    public Command requestScore() {
        return Requests.hold("Superstructure.RequestScore", want -> wantScore = want);
    }

    /*
     * The same requests, for autos: each one asks, then ENDS when the job is done, so an auto can
     * run them one after another. Give each a timeout in the auto so a missed piece can't stall
     * the whole routine: superstructure.intakeUntilHolding().withTimeout(Seconds.of(3))
     */

    /** Asks to intake until a piece is in. */
    public Command intakeUntilHolding() {
        return requestIntake()
                .until(() -> state == State.HOLDING)
                .named("Superstructure.IntakeUntilHolding");
    }

    /** Asks to score, and ends when the piece is out and the robot is back to IDLE. */
    public Command scoreUntilDone() {
        return Command.noRequirements(
                        coroutine -> {
                            if (!hasGamePiece()) {
                                RobotLog.event(
                                        "Superstructure: asked to score with no game piece;"
                                                + " skipped");
                                return;
                            }
                            wantScore = true;
                            coroutine.waitUntil(() -> state == State.SCORING);
                            coroutine.waitUntil(() -> state != State.SCORING);
                        })
                .whenCanceled(() -> wantScore = false)
                .whenExited(() -> wantScore = false)
                .named("Superstructure.ScoreUntilDone");
    }

    /* ------------------------------------------------------------------------------------ */
    /* The state machine                                                                     */
    /* ------------------------------------------------------------------------------------ */

    /**
     * Builds the state machine. Each opmode builds its own and runs it while that opmode is enabled
     * (see {@code DriveTeleop} and {@code ExampleChoreoAuto}); it starts over from IDLE each time.
     */
    public StateMachine createStateMachine() {
        final var machine = new StateMachine("Superstructure");

        /* ---- States: what EVERY mechanism does in each state ---- */

        final var idle =
                machine.addState(
                        Command.parallel(
                                        mechanism1.goTo("Stow", Mechanism1.STOW), mechanism2.stop())
                                .named("Superstructure.Idle"));

        // Ends by itself when the piece is in (see intaking's whenComplete transition)
        final var intaking =
                machine.addState(
                        Command.parallel(
                                        mechanism1.goTo("Intake", Mechanism1.INTAKE),
                                        mechanism2.intake())
                                .until(this::hasGamePiece)
                                .named("Superstructure.Intaking"));

        // Carry the piece at the scoring position, so scoring can start right away
        final var holding =
                machine.addState(
                        Command.parallel(
                                        mechanism1.goTo("Score", Mechanism1.SCORE),
                                        mechanism2.hold())
                                .named("Superstructure.Holding"));

        // Only eject() has to finish for the state to be done; mechanism1 just keeps holding.
        final var scoring =
                machine.addState(
                        Command.parallel(mechanism2.eject())
                                .optional(mechanism1.goTo("Score", Mechanism1.SCORE))
                                .named("Superstructure.Scoring"));

        machine.setInitialState(idle);

        /* ---- Transitions: when to move from one state to another ---- */

        idle.switchTo(intaking).when(() -> wantIntake && !hasGamePiece());
        idle.switchTo(holding).when(this::hasGamePiece);

        intaking.switchTo(holding).whenComplete();
        intaking.switchTo(idle).when(() -> !wantIntake);

        // "wantScore" alone isn't enough: wait until the mechanism is actually in place
        holding.switchTo(scoring).when(() -> wantScore && mechanism1.isAt(Mechanism1.SCORE));
        holding.switchTo(idle).when(() -> !hasGamePiece());

        scoring.switchTo(idle).whenComplete();

        /* ---- LOGGING: remember and record every state change ---- */

        idle.onEnter(() -> enter(State.IDLE));
        intaking.onEnter(() -> enter(State.INTAKING));
        holding.onEnter(() -> enter(State.HOLDING));
        scoring.onEnter(() -> enter(State.SCORING));

        return machine;
    }

    /**
     * LOGGING: called once each time the state changes. The event line gives whoever reads the log
     * the exact moment; the periodic "State" entry gives the timeline.
     */
    private void enter(State next) {
        if (next != state) { // (the state machine starting up in IDLE isn't a change)
            RobotLog.event("Superstructure: " + state + " -> " + next);
        }
        state = next;
    }

    /* ------------------------------------------------------------------------------------ */
    /* Logging and the side-view drawing                                                     */
    /* ------------------------------------------------------------------------------------ */

    private static final Color8Bit BACKGROUND = new Color8Bit(20, 24, 32);
    private static final Color8Bit GRAY = new Color8Bit(110, 110, 120);
    private static final Color8Bit PIECE_COLOR = new Color8Bit(245, 245, 245);

    private static Color8Bit colorOf(State state) {
        return switch (state) {
            case IDLE -> GRAY;
            case INTAKING -> new Color8Bit(40, 200, 90);
            case HOLDING -> new Color8Bit(60, 120, 255);
            case SCORING -> new Color8Bit(255, 60, 60);
        };
    }

    /*
     * A stick-figure side view, in meters: a bar across the top colored by state, Mechanism 1 as
     * a line that pivots, and a white tip on it while Mechanism 2 has a piece. It works on the
     * real robot too. TODO: redraw for the real robot (add a root per mechanism).
     */
    private final LoggedMechanism2d drawing = new LoggedMechanism2d(1.2, 1.2, BACKGROUND);
    private final LoggedMechanismLigament2d stateBar =
            drawing.getRoot("StateBar", 0.05, 1.12)
                    .append(new LoggedMechanismLigament2d("State", 1.1, 0, 14, GRAY));
    private final LoggedMechanismLigament2d mechanism1Line =
            drawing.getRoot("Pivot", 0.4, 0.3)
                    .append(
                            new LoggedMechanismLigament2d(
                                    "Mechanism1",
                                    Mechanism1.LENGTH_METERS,
                                    90,
                                    10,
                                    new Color8Bit(170, 90, 255)));
    private final LoggedMechanismLigament2d pieceLine =
            mechanism1Line.append(
                    new LoggedMechanismLigament2d("GamePiece", 0.12, 0, 8, BACKGROUND));

    /**
     * LOGGING: the superstructure's decisions, every loop.
     *
     * <p>"State" says what the robot was doing when something went wrong ("brownout while
     * SCORING"). The requests are logged too: "the driver asked and nothing happened" is the first
     * thing to check after a bad match.
     */
    private void periodic() {
        table.log("State", state.name());
        table.log("Has Game Piece", hasGamePiece());
        table.log("Ready To Score", readyToScore());
        table.log("Want Intake", wantIntake);
        table.log("Want Score", wantScore);

        stateBar.setColor(colorOf(state));
        mechanism1Line.setAngle(mechanism1.getAngle().in(Degrees));
        pieceLine.setColor(hasGamePiece() ? PIECE_COLOR : BACKGROUND);
        table.log("Drawing", drawing);
    }
}
