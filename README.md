# 2025-2026 Season Teamcode

This repository contains all the code myself and my assistant captain wrote for the 2025-2026 season of FTC. All code is in the teamcode folder.

TeleOpDecode.java contains the teleop code, while DecodeV2BLUE.java contains the auto code.

## Technical Overview

### Localization and Closed-Loop Movement

Road Runner is used to continuously estimate the robot's `Pose2d`, giving access to its estimated X/Y position and heading. Autonomous actions use this feedback instead of relying only on fixed timing. For example, the intake routine drives while constantly updating localization and stops when the robot passes a specific field coordinate.

Heading correction is handled using IMU feedback. The robot calculates:

```java
error = targetHeading - currentHeading;
```

Motor power is then selected based on the size and sign of the error. Large errors produce faster rotation, while power is reduced near the target to limit overshoot. This creates a simple closed-loop heading controller with progressively finer corrections.

### Field-Centric Mecanum Drive

TeleOp supports both robot-centric and field-centric driving. In field-centric mode, joystick translation inputs are rotated using the robot's IMU heading:

```text
x' = x cos(θ) - y sin(θ)
y' = x sin(θ) + y cos(θ)
```

This allows the driver to control movement relative to the field regardless of which direction the robot is facing.

Mecanum motor outputs are normalized before being applied so that the requested translation and rotation ratios are preserved without commanding motor powers outside the valid range.

### Voltage Compensation

Motor behavior changes as battery voltage drops during a match, so several systems use live voltage measurements to compensate.

Drive and turning power are scaled relative to a nominal 14 V supply:

```java
voltageScale = voltage / 14.0;
power = requestedPower / voltageScale;
```

The shooter uses a separately tuned linear compensation model:

```java
outTakePower = -0.0393701 * voltage + 0.997244;
```

This was experimentally calibrated to produce more consistent shooter performance across different battery voltages.

### State-Based Mechanism Sequencing

The outtake operates as a timed sequence of mechanism states rather than requiring the driver to manually coordinate each action.

A firing cycle transitions through states equivalent to:

```text
SPIN_UP
   ↓
INDEX_UP
   ↓
FIRE
   ↓
RESET
   ↓
WAIT_FOR_NEXT_SHOT
```

The sequence automatically controls shooter motors, servo positions, and delays for three consecutive shots.

Autonomous operation follows the same general state-based structure at a higher level:

```text
NAVIGATE → SHOOT → NAVIGATE → INTAKE → NAVIGATE → SHOOT
```

Breaking behavior into these predictable stages makes complex autonomous actions easier to tune and debug.

### Driver-Assisted Automation

TeleOp includes automated heading alignment to a predefined shooting angle. When activated, IMU feedback automatically rotates the robot toward the target while still providing a trigger-based driver override.

This allows repetitive precision tasks to be automated without removing manual control from the drivers.

### Telemetry and Debugging

Telemetry is integrated throughout the control loops to expose internal robot state during testing, including:

```text
X / Y localization
Robot heading
Heading error
Shooter power
Voltage-compensated values
IMU initialization status
```

Displaying these values in real time was important for tuning localization, diagnosing heading errors, calibrating shooter behavior, and verifying autonomous movement.
