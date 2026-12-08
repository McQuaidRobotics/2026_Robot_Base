# 2026_Robot_Base: 2027 branch

The season-independent McQuaid Robotics robot base, moved to **WPILib 2027** (SystemCore,
Java 25). It is laid out after the Commands v3 FSM template
(`Robot_FSM_Template-Commandv3`):

- **Commands v3** and **opmodes**. Each Driver Station mode lists its own opmodes.
- A **state machine** (`superstructure/Superstructure.java`) runs every mechanism. Buttons and
  autos only make requests.
- **Choreo** autos (Commands v3 `AutoFactory`). Each auto is its own opmode.
- **LimelightLib 2** for vision.
- **AdvantageKit** logging, as in 2026 (`Robot extends LoggedOpModeRobot`). View it live or from
  the log file in **AdvantageScope**. How to log something is in
  [`RobotLog.java`](src/java/igknighters/RobotLog.java).
- **CTRE Phoenix 6** swerve. The values are the 2026 first bot's.

Start reading at [`Robot.java`](src/java/igknighters/Robot.java). Its header maps the project.

## Opmodes

Opmodes replace the 2026 `autoChooser`/`testChooser` and the `teleopInit`/`autonomousInit`
methods. Every class in `igknighters.opmodes` marked `@Teleop`, `@Autonomous` or `@Utility`
shows up on the Driver Station. It is created when picked, and what it sets up ends with it.

| Mode | Opmode | File |
|---|---|---|
| Teleop | Drive | `opmodes/teleop/DriveTeleop.java` |
| Autonomous | Do Nothing | `opmodes/auto/DoNothingAuto.java` |
| Autonomous | Example: Score, Fetch, Score (Choreo) | `opmodes/auto/ExampleChoreoAuto.java` |
| Utility | SysId Drivetrain | `opmodes/utility/SysIdUtility.java` |

**New auto:** draw the paths in Choreo on the blue side (they are mirrored on red) and save the
project into `src/main/deploy/choreo/`. Then copy `ExampleChoreoAuto.java` and change the
`@Autonomous` name and the trajectory names.

## Controls (Xbox, port 0)

| Input | Does |
|---|---|
| Left stick / right stick X | Drive (field-centric) / turn, with the 2026 stick curves |
| Left bumper (hold) | Point the robot where the right stick points (left stick still drives) |
| Menu (start) | Reset which way is "forward" |
| Right trigger (hold) | Intake |
| Right bumper (hold) | Score, once in position |
| View (back) | Stop trusting the Limelights / trust them again |

To scale all driving speed for demos or a new driver, change **Tunables › Drive › Detune**.

## The state machine

```
IDLE      ──intake requested (no piece)──▶ INTAKING
IDLE      ──a piece shows up─────────────▶ HOLDING
INTAKING  ──piece is in──────────────────▶ HOLDING
INTAKING  ──intake request ends──────────▶ IDLE
HOLDING   ──score requested, and in place▶ SCORING
HOLDING   ──piece fell out───────────────▶ IDLE
SCORING   ──piece is out─────────────────▶ IDLE
```

`Mechanism1` (goes to positions) and `Mechanism2` (spins, with a game piece sensor) are
placeholders. Copy them for the real mechanisms. The checklist for adding a state is in
`Superstructure.java`'s header.

## Running without hardware (prototyping)

Run the whole robot code with the swerve or any mechanism unplugged, as in 2026. Switch pieces
off in `Constants.HARDWARE`:

```java
public static final Hardware HARDWARE = new Hardware(false, true, true);  // no drivetrain
```

A piece that's off creates no devices (no CAN errors) and stands in for itself:

| Off | Reports back |
|---|---|
| Drivetrain (`NoDrivetrain`) | Stands still for driving and SysId; drives Choreo paths perfectly, so autos run every step on time |
| Mechanism1 | Always exactly at its target, so the state machine moves on |
| Mechanism2 | Gets a game piece the moment it's told to intake, and loses it when told to eject |

Anything off raises a red **"Running WITHOUT: ..."** alert on the dashboard and is recorded as
`HardwareOff` in the log metadata, so it can't sneak onto the field unnoticed.
`NoHardwareSmokeTest` runs every opmode with everything off.

New mechanisms keep this up by being copied from `Mechanism1`/`Mechanism2`. The checklist is in
`Superstructure.java`'s header. (If you ever want AdvantageKit log *replay*, its IO-layer pattern
would replace this. It's a bigger rewrite of each mechanism, so it isn't done here.)

## Drive commands and utilities

- `subsystems/drivetrain/DriveCommands.java` (2026's `SwerveCommands` and heading-lock commands):
  - `driveTo(...)`: drive to a pose and end when there.
  - `driveFacing(...)`: drive while facing a heading. The left bumper uses it to point where the
    right stick points.
  - `isAt(...)`, `isAtVelocity(...)`, `stop(...)`, `resetHeading(...)` (2026's `zeroGyro`).
- **Alliance flipping:** `DriveCommands.forAlliance(bluePose)`, or Choreo's `ChoreoAllianceFlipUtil`
  directly. It replaces 2026's `AllianceSymmetry`, which only knew the 2022-2025 fields (2026 ran
  with 2025's) and whose `flipHeading()` was wrong for rotated and left-right fields. Choreo's flips
  the same way as the paths. Set the field type once per season with
  `ChoreoAllianceFlipUtil.setFlipper(...)` if it isn't rotated.
- `util/LerpTable.java`: lookup tables with straight lines between points (stick curves, shooter
  speed by distance), plus `inverseLerp`.
- `RobotIdentity.java`: one program for several robots, picked by the controller's serial number,
  each with its own Tuner X file in `generated/`. Update the serial numbers for the SystemCores.

## Vision in the simulator

LimelightLib has no simulation, so `subsystems/vision/VisionSimulator.java` stands in for the
cameras in sim (ported from 2026). Each pretend camera looks out at an angle (`Vision.SIM_CAMERAS`;
TODO: match the real mounts). When an AprilTag is in its view and range, it reports where the
robot *really* is, plus noise that grows with distance, and now and then drops a frame. Those go
through the same `Vision` code as real frames: same logging, same LED status.

- **"Really" is:** the drivetrain's wheels-and-gyro-only odometry, updated on every CTRE odometry
  sample. The simulated swerve has no wheel slip, so that's exact. In 2026 the truth was the
  robot's own estimate, so vision could only add noise, never fix drift.
- **Tag positions:** `src/main/deploy/apriltags/2026-rebuilt.json`, since 2027 WPILib doesn't ship
  layouts yet. Swap in the 2027 layout when it's out.
- **Noise:** 0.5 cm at 1 m, growing with distance² (about 8 cm at 4 m). It's seeded, so sim runs
  are repeatable. TODO: tune against real logs.
- **Test:** `OpModeSmokeTest`'s "Test: Vision" knocks the estimate 0.5 m off while standing still
  and checks that vision pulls it back.

## Pose predictor

`util/PosePredictor.java`, updated every loop by `Robot`. Ask it where the robot will be a moment
from now, for aiming while moving: `robot.posePredictor.predict(seconds)` (and
`predictVelocity(seconds)`). It uses position + velocity·t + ½·acceleration·t². While a Choreo path
runs, it's nudged toward where the path will be.

In AdvantageScope, `PosePredictor/Predicted` is its guess 0.1 s ahead (show it as a ghost robot).
`PosePredictor/Error (m)` and `Error (deg)` say how far off that guess turned out to be. Use those
to tune it on the real robot.

Fixed from 2026's version: the acceleration term was always zero (`1 / 2` is integer division),
heading was predicted turning the wrong way and wrapped wrong past -180°, the Choreo blend pushed
away from the path, and the Pigeon's robot-relative accelerations were mixed with field-relative
speeds. `src/test/java/igknighters/util/PosePredictorTest.java` checks each of these.

## LEDs

One strip on one Smart I/O port, split in two halves (`subsystems/leds/Leds.java`). Each half is its
own Commands v3 mechanism, so each follows its own state, and a flash on one never touches the
other. What they show is set up in `Robot.setUpLeds()`, and works while disabled too.

| Half | Follows | Colors |
|---|---|---|
| Top | Vision (`Vision.status()`) | red blinking: camera unplugged, orange: ignored, yellow: no tags, green: locked on |
| Bottom | Superstructure state | alliance color: idle, yellow breathing: intaking, blue: holding, red: scoring. Flashes green for 1 s on pickup |

On SystemCore, LED strips and digital inputs share the Smart I/O ports, so `Constants.LEDs.PORT`
can't be a port the `DIO` constants use. Set the real port and the length of each half in
`Constants.LEDs`.

## Choreo is an unreleased build (for now)

ChoreoLib's Commands v3 support was merged on 2026-12-02 but hasn't been released yet. The
official vendordep is installed, and its jars come from Choreo's own CI build, committed in
`libs/maven/`. When Choreo publishes the release, delete `libs/` and the `exclusiveContent`
block in `build.gradle`. Details are in [`libs/README.md`](libs/README.md).

## Build, test, simulate

```
./gradlew build        # compile, format (spotless), and run the tests
./gradlew run          # simulator GUI
```

In the simulator, drag **Keyboard 0** onto **Joystick 0** to drive from the keyboard
(`simgui-ds.json`; the simulator rewrites it when it closes, so `git checkout simgui-ds.json`
brings the keys back):

| Keys | Controller |
|---|---|
| W A S D | Left stick (drive) |
| Q / E | Right stick X (turn) |
| T / G | Right stick Y (with Q/E: where to point, while Left Shift is held) |
| Left Shift | Left bumper (point with the right stick) |
| Space | Right trigger (intake) |
| F | Right bumper (score) |
| R | Menu (reset forward) |
| V | View (vision on/off) |
| 1 2 3 4 | A B X Y (SysId: V or R with 3/4) |

The sim GUI shows the superstructure drawing, alerts and the LED strip. For the field, connect
AdvantageScope to the simulator.

In the simulator, **pick an alliance station before enabling an auto**. Choreo won't start a
routine while the alliance is unknown (it needs it to mirror the paths), and only raises an alert.

`src/test/java/igknighters/OpModeSmokeTest.java` starts the whole robot in simulation and
enables every opmode. The example auto must score its preload, and a short test path must end
where it should. CI runs it on every PR.

## Not carried over from 2026 (still on `main` and `avoidance`)

These were written against the 2026 `edu.wpi.first` API and need porting before they can come
back:

- `wayfinder`, `vroom`, `Repulsor`: path planning and avoidance (the `avoidance` branch)
- `sham`: physics sim. Replaced by CTRE's built-in swerve sim and `simulation/SuperstructureSim`
- `monologue`, `Log`, `Telemetry`, `FieldVisualizer`: replaced by AdvantageKit through
  `RobotLog` and `SwerveTelemetry`
- `Luma` object detection (photonlib has no 2027 build in use here)
- VisualVM/JMX profiling flags in `build.gradle` (the 2026 version used the roboRIO address)
- Second-bot and demo-bot swerve constants (serial-number switching). Only the first bot's
  values are in `TunerConstants`.

## Before running on a real robot

- Regenerate `generated/TunerConstants.java` with Tuner X for the 2027 drivetrain.
- Search for `TODO`. Every placeholder (mechanism IDs, gains, positions, field size) is marked.
- Limelights: the names are in `Constants.Vision.CAMERAS`. The mounting poses come from each
  camera's web page, as in 2026.
- Check that vision timestamps line up. Phoenix 2027 dropped `fpgaToCurrentTime`, so they are
  passed to `addVisionMeasurement` as is.
