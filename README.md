# FTC DECODE Robot Control | 2025-2026

Java control software for a FIRST Tech Challenge robot with a mecanum drivetrain, dual-motor shooter, and ball intake. The V5 implementation combines driver control, autonomous field navigation, encoder-based shooter feedback, and camera experiments.

I developed this project with my team's assistant captain. The team-authored robot logic lives in [TeamCode](TeamCode/src/main/java/org/firstinspires/ftc/teamcode); the project also includes the FTC Robot Controller application and SDK build configuration.

**Engineering focus:** feedback control, finite-state machines, odometry, signal processing, and hardware integration.

## What the robot software does

- **Navigates autonomously:** four alliance-specific routines coordinate movement, collection, and shooting using live position and heading estimates.
- **Adapts shooter output:** distance to the goal determines a target encoder speed; a feedforward model and proportional correction set motor power.
- **Coordinates mechanisms during driver control:** a timer-driven state machine handles single- and three-ball shots while the normal TeleOp loop continues processing driving inputs.
- **Carries position between modes:** autonomous saves its final pose, and TeleOp restores it for distance calculations and assisted navigation.

## Code map

An *OpMode* is a program selected on the FTC Driver Station.

| File | Responsibility |
| --- | --- |
| [TeleOpDecodeV5.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TeleOpDecodeV5.java) | Driver inputs, mecanum mixing, shooter feedback and state machine, intake toggles, and saved-pose restoration. |
| [RobotCords.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotCords.java) | Shared navigation, goal-distance calculation, autonomous shooting, intake, and mechanism positioning. Also contains experimental movement helpers. |
| [DecodeV5Red.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DecodeV5Red.java) / [DecodeV5Blue.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DecodeV5Blue.java) | Multi-cycle autonomous routes with three shooting sequences and three collection passes. The final collection is retained for TeleOp. |
| [DecodeV5RedFar.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DecodeV5RedFar.java) / [DecodeV5BlueFar.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DecodeV5BlueFar.java) | Shorter routes that move to a shooting pose, fire, and reposition. |
| [Vision.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Vision.java) | Standalone experiment comparing webcam and Limelight AprilTag measurements and estimating colored-ball positions. |

## Technical design

### Position feedback and autonomous movement

V5 reads position, heading, and velocity directly from a **goBILDA Pinpoint** odometry computer. The field coordinate convention is:

```text
fieldX = -pinpointY
fieldY =  pinpointX
```

The active navigation method, `driveToPose(x, y, heading, runIntake)`, calculates displacement to a target, rotates that displacement into the robot frame, and combines translation with heading correction. Translation power varies with remaining distance and receives an additional boost when measured speed falls below a threshold. Wheel commands are normalized after combining translation and rotation.

The configured completion thresholds are **0.5 inches of position error** and **1 degree of heading error**. These are controller tolerances, not measured accuracy claims. Navigation can also start the intake within 40 inches of a target, overlapping collection preparation with movement.

All four autonomous programs save their final X, Y, and heading to Android `SharedPreferences`. TeleOp restores those values on its first loop. Driver-controlled movement is robot-centric; preset navigation uses the field pose.

### Distance-based shooter control

The shooter motors receive power commands, with feedback calculated in Java from the left shooter's encoder. A rolling buffer holds 25 velocity samples. Least-squares regression estimates acceleration, followed by exponential smoothing with a weight of 0.4. The controller uses this acceleration to adjust the average velocity toward an estimate of current speed.

The distance and power models are:

```text
targetSpeed = 663 - 0.812*d + 0.0189*d^2
basePower   = 0.0967 + 0.000379*targetSpeed + 0.000000238*targetSpeed^2
power       = basePower*modifier + 0.002*(targetSpeed - estimatedSpeed)
```

Here, `d` is goal distance in inches and speed is measured in encoder ticks per second. The modifier supports manual tuning. Both implementations cap the command at 0.85; the autonomous helper also enforces a lower bound of zero.

This combines a feedforward estimate of required power with proportional feedback from measured speed. Telemetry exposes measured and estimated speed, acceleration, target speed, power, and goal distance for tuning.

### Shooter state machine

Both TeleOp and the autonomous helper define an explicit `OuttakeState` enum. The TeleOp firing sequence is:

```mermaid
stateDiagram-v2
    IDLE --> SPIN_UP: Toggle pre-spin
    SPIN_UP --> IDLE: Toggle off
    IDLE --> AWAIT_SHOT: Request shot
    SPIN_UP --> AWAIT_SHOT: Request shot
    AWAIT_SHOT --> SHOOT: Speed and time thresholds met
    SHOOT --> WAIT_AFTER_SHOT: Feed ball and decrement count
    WAIT_AFTER_SHOT --> AWAIT_SHOT: More balls remain
    WAIT_AFTER_SHOT --> IDLE: Sequence complete
```

TeleOp advances this sequence once per main-loop iteration. It requires the estimated speed to reach the target and the wait timer to reach 300 ms before feeding; the post-shot hold is also 300 ms. The autonomous helper uses a 600 ms pre-shot threshold.

The TeleOp shooter update is nonblocking. Autonomous `shootThreeBalls()` wraps the state machine in a blocking loop, and assisted navigation also blocks the normal TeleOp loop until it finishes or is interrupted. This distinction defines which activities can run together in the current implementation.

### Vision and path experiments

`Vision.java` configures webcam AprilTag detection and separate green/purple color-blob processors. It filters blobs by circularity, contour area, and radius, then estimates ball positions from apparent size and camera geometry. It also displays Limelight tag-distance estimates alongside webcam measurements.

`RobotCords.java` includes a cubic Bezier experiment with derivative-based tangent calculation and a sampled arc-length table. Distance along the curve is mapped back to its parameter using binary search and interpolation.

These are exploratory components. The four current autonomous routes call `driveToPose`; they do not call the Bezier follower or use vision to choose their routes.

## Driver controls

| Input | Action |
| --- | --- |
| Gamepad 1 sticks | Drive and turn; Back toggles between the two stick layouts. |
| Gamepad 1 right bumper | Toggle intake. |
| Gamepad 1 left bumper | Toggle shooter pre-spin while idle or pre-spinning. |
| Gamepad 1 A / B | Request one / three shots when idle or pre-spinning. |
| Gamepad 1 left trigger + D-pad | Navigate to an alliance-specific preset. |
| Gamepad 1 right trigger | Interrupt `driveToPose` navigation. |
| Gamepad 1 X | Reset pose to the selected alliance's starting position. |
| Gamepad 2 D-pad up / down | Select red / blue alliance. |
| Gamepad 2 D-pad right / left | Increase / decrease the shooter modifier by 0.025 per press. |

## Hardware and setup

| Configuration name | Hardware |
| --- | --- |
| `FL`, `FR`, `BL`, `BR` | Four drivetrain motors |
| `OL`, `OR` | Shooter motors; `OL` supplies encoder feedback |
| `IM`, `IM2` | Intake/feed motors |
| `OS` | Shooter feed servo |
| `CS1`, `CS2` | Mechanism positioning servos |
| `OP` | goBILDA Pinpoint odometry computer |
| `limelight` | Limelight 3A using pipeline 0 |
| `Webcam 1` | Webcam for the standalone Vision OpMode |

Pinpoint is configured for goBILDA 4-bar odometry pods with offsets of -84 mm and -168 mm. These settings, motor directions, servo positions, and shooter coefficients are specific to this robot.

Open the project root in Android Studio, configure the Android SDK, sync Gradle, and match the Robot Controller hardware configuration to the names above. Build the application with:

```powershell
.\gradlew.bat :TeamCode:assembleDebug
```

The checked-in configuration declares FTC SDK 10.2.0, Android Gradle Plugin 8.9.2, and Gradle 8.11.1. Compatibility of that SDK pin with the V5 Pinpoint and artifact-vision APIs still needs build verification. Road Runner and FTC Dashboard dependencies remain declared, but the current V5 Java files do not use them.

## Development priorities

The next improvements are to share one shooter controller between TeleOp and autonomous, add consistent cancellation and timeouts to blocking routines, and validate the vision experiments against measured distances. Repeatable shooting and navigation benchmarks would make it possible to quantify changes to the control models.

See [LICENSE](LICENSE) for the repository's license.
