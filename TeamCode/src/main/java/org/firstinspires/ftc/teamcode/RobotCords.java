package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayList;

/** Shared Pinpoint navigation and mechanism routines for the DECODE robot. */
public class RobotCords {
    private static final double ACCELERATION_SMOOTHING = 0.4;
    private static final double POSITION_TOLERANCE_INCHES = 0.5;
    private static final double HEADING_TOLERANCE_DEGREES = 1;
    private static final double INTAKE_START_DISTANCE_INCHES = 40;

    private final LinearOpMode opMode;
    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final DcMotor intakeMotor;
    private final DcMotor feedMotor;
    private final DcMotor leftShooter;
    private final DcMotor rightShooter;
    private final Servo feedServo;
    private final Servo storageServo1;
    private final Servo storageServo2;
    public boolean redAlliance;
    private final GoBildaPinpointDriver pinpoint;
    private final Limelight3A limelight;

    private double targetSpeed = 700;
    private double basePower = 0.5;
    private double measuredShooterSpeed = 0;
    private double estimatedShooterSpeed = 0;
    private double shooterAcceleration = 0;
    private double shooterPower = 0;
    private double shooterPowerModifier = 0.9;
    private int shotsRemaining = 3;
    private final double[] velocitySamples = new double[26];
    private final double[] sampleIntervals = new double[26];

    private enum OuttakeState {
        IDLE,
        SPIN_UP,
        AWAIT_SHOT,
        SHOOT,
        WAIT_AFTER_SHOT,
        FIND_MODIFIER,
        FIND_MODIFIER_SPIN_UP,
        FIND_MODIFIER_RUN
    }

    private OuttakeState outtakeState = OuttakeState.IDLE;
    private final ElapsedTime outtakeTimer = new ElapsedTime();
    private final ElapsedTime tickTimer = new ElapsedTime();
    private double filteredAcceleration = 0.0;

    /**
     * Fits velocity against sample time and smooths the slope. Sample indices 1..25 hold velocities
     * in ticks/second; index 0 stores encoder history.
     */
    private double estimateShooterAcceleration() {
        int sampleCount = velocitySamples.length - 1;

        ArrayList<Double> times = new ArrayList<>();
        ArrayList<Double> velocities = new ArrayList<>();

        // Reconstruct sample times from oldest to newest using the recorded loop intervals.
        double elapsedSeconds = 0.0;
        double[] timestamps = new double[sampleCount + 1];
        for (int k = sampleCount; k >= 1; k--) {
            double dt = sampleIntervals[k];
            if (Double.isNaN(dt) || dt <= 1e-9) {
                dt = 1e-6;
            }
            elapsedSeconds += dt;
            timestamps[k] = elapsedSeconds;
        }

        for (int k = 1; k <= sampleCount; k++) {
            double v = velocitySamples[k];
            if (Double.isNaN(v)) {
                continue;
            }
            times.add(timestamps[k]);
            velocities.add(v);
        }

        int validSampleCount = times.size();
        if (validSampleCount < 2) {
            return filteredAcceleration;
        }

        double sumTime = 0.0, sumVelocity = 0.0, sumTimeSquared = 0.0, sumTimeVelocity = 0.0;
        for (int i = 0; i < validSampleCount; i++) {
            double t = times.get(i);
            double v = velocities.get(i);
            sumTime += t;
            sumVelocity += v;
            sumTimeSquared += t * t;
            sumTimeVelocity += t * v;
        }

        double denominator = validSampleCount * sumTimeSquared - sumTime * sumTime;
        double slope;
        // Retain the previous estimate when timestamps cannot support a stable fit.
        if (Math.abs(denominator) < 1e-9) {
            slope = filteredAcceleration;
        } else {
            slope = (validSampleCount * sumTimeVelocity - sumTime * sumVelocity) / denominator;
        }

        // Exponential smoothing reduces variation between successive fits.
        filteredAcceleration =
                ACCELERATION_SMOOTHING * slope
                        + (1.0 - ACCELERATION_SMOOTHING) * filteredAcceleration;

        return filteredAcceleration;
    }

    public RobotCords(
            LinearOpMode opMode,
            DcMotor frontLeft,
            DcMotor frontRight,
            DcMotor backLeft,
            DcMotor backRight,
            DcMotor intakeMotor,
            DcMotor feedMotor,
            DcMotor leftShooter,
            DcMotor rightShooter,
            Servo feedServo,
            GoBildaPinpointDriver pinpoint,
            Servo storageServo1,
            Servo storageServo2,
            Limelight3A limelight,
            boolean redAlliance) {
        this.opMode = opMode;
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
        this.intakeMotor = intakeMotor;
        this.feedMotor = feedMotor;
        this.leftShooter = leftShooter;
        this.rightShooter = rightShooter;
        this.feedServo = feedServo;
        this.pinpoint = pinpoint;
        this.storageServo1 = storageServo1;
        this.storageServo2 = storageServo2;
        this.limelight = limelight;
        this.redAlliance = redAlliance;
    }

    private void stopMotors() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    /** Runs the shooter calibration sequence until it completes or the OpMode stops. */
    public void calibrateShooter() {
        outtakeState = OuttakeState.FIND_MODIFIER;
        while (outtakeState != OuttakeState.IDLE && opMode.opModeIsActive()) {
            updateShooterFeedback();
            updateOuttake();
        }
        updateShooterFeedback();
        updateOuttake();
    }

    /** Fires a three-ball sequence. This method blocks the calling OpMode loop. */
    public void shootThreeBalls() {
        feedMotor.setPower(-0.6);
        outtakeTimer.reset();
        shotsRemaining = 3;
        outtakeState = OuttakeState.AWAIT_SHOT;
        while (outtakeState != OuttakeState.IDLE && opMode.opModeIsActive()) {
            updateShooterFeedback();
            updateOuttake();
            opMode.telemetry.update();
        }
        updateShooterFeedback();
        updateOuttake();
        opMode.telemetry.update();
    }

    /** Advances the autonomous shooter state using the latest feedback and timer values. */
    private void updateOuttake() {
        switch (outtakeState) {
            case IDLE:
                rightShooter.setPower(0);
                leftShooter.setPower(0);
                feedServo.setPosition(0.08);
                break;
            case SPIN_UP:
                rightShooter.setPower(shooterPower);
                leftShooter.setPower(shooterPower);
                feedServo.setPosition(0.08);
                break;

            case AWAIT_SHOT:
                rightShooter.setPower(shooterPower);
                leftShooter.setPower(shooterPower);
                feedServo.setPosition(0.08);
                feedMotor.setPower(-0.6);
                if (estimatedShooterSpeed >= targetSpeed && outtakeTimer.milliseconds() >= 600) {
                    feedMotor.setPower(0);
                    outtakeState = OuttakeState.SHOOT;
                }
                break;

            case SHOOT:
                rightShooter.setPower(shooterPower);
                leftShooter.setPower(shooterPower);
                feedServo.setPosition(0.25);
                outtakeTimer.reset();
                shotsRemaining--;
                outtakeState = OuttakeState.WAIT_AFTER_SHOT;
                break;

            case WAIT_AFTER_SHOT:
                rightShooter.setPower(shooterPower);
                leftShooter.setPower(shooterPower);
                feedServo.setPosition(0.25);
                if (outtakeTimer.milliseconds() >= 300) {
                    if (shotsRemaining <= 0) {
                        outtakeState = OuttakeState.IDLE;
                    }
                    if (shotsRemaining > 0) {
                        outtakeState = OuttakeState.AWAIT_SHOT;
                        outtakeTimer.reset();
                    }
                }
                break;

            case FIND_MODIFIER:
                rightShooter.setPower(0.5);
                leftShooter.setPower(0.5);
                outtakeState = OuttakeState.FIND_MODIFIER_SPIN_UP;
                break;

            case FIND_MODIFIER_SPIN_UP:
                rightShooter.setPower(0.8);
                leftShooter.setPower(0.8);
                if (estimatedShooterSpeed >= 600) {
                    outtakeState = OuttakeState.FIND_MODIFIER_RUN;
                    outtakeTimer.reset();
                }
                break;

            case FIND_MODIFIER_RUN:
                rightShooter.setPower(0.5);
                leftShooter.setPower(0.5);
                if (outtakeTimer.milliseconds() >= 4000 && Math.abs(shooterAcceleration) <= 15) {
                    shooterPowerModifier = 730.0 / measuredShooterSpeed;
                    outtakeState = OuttakeState.IDLE;
                }
                if (outtakeTimer.milliseconds() >= 6000) {
                    outtakeState = OuttakeState.IDLE;
                }
                break;
        }
    }

    /** Updates the distance-based shooter command and rolling encoder samples. */
    private void updateShooterFeedback() {
        double totalVelocity = 0;
        for (int i = 1; i < velocitySamples.length; i++) {
            totalVelocity += velocitySamples[i];
        }

        double sampleWindowSeconds = 0;
        for (int i = 1; i < sampleIntervals.length; i++) {
            sampleWindowSeconds += sampleIntervals[i];
        }

        double goalDistance = distanceToGoal();
        shooterAcceleration = estimateShooterAcceleration();
        measuredShooterSpeed = totalVelocity / (velocitySamples.length - 1);
        // Extrapolate from the window average toward the current shooter speed.
        estimatedShooterSpeed =
                measuredShooterSpeed + shooterAcceleration * sampleWindowSeconds / 2;
        // Goal distance is in inches; target speed is in encoder ticks/second.
        targetSpeed = 663 + -0.812 * goalDistance + 0.0189 * Math.pow(goalDistance, 2);
        basePower = 0.0967 + 0.000379 * targetSpeed + 0.000000238 * Math.pow(targetSpeed, 2);
        shooterPower =
                Math.max(
                        Math.min(
                                basePower * shooterPowerModifier
                                        + 0.002 * (targetSpeed - estimatedShooterSpeed),
                                0.85),
                        0);

        // Shift the rolling sample buffers; index 0 retains the previous reading/time.
        for (int i = sampleIntervals.length - 2; i > 0; i--) {
            sampleIntervals[i + 1] = sampleIntervals[i];
        }

        sampleIntervals[1] = (tickTimer.seconds() - sampleIntervals[0]);
        sampleIntervals[0] = tickTimer.seconds();

        for (int i = velocitySamples.length - 2; i > 0; i--) {
            velocitySamples[i + 1] = velocitySamples[i];
        }

        velocitySamples[1] =
                (leftShooter.getCurrentPosition() - velocitySamples[0]) / (sampleIntervals[1]);
        velocitySamples[0] = leftShooter.getCurrentPosition();

        opMode.telemetry.addData("totalTimeElapsed", sampleWindowSeconds);
        opMode.telemetry.addData("encoder speed", Math.round(measuredShooterSpeed));
        opMode.telemetry.addData("encoder speed (calculated)", Math.round(estimatedShooterSpeed));
        opMode.telemetry.addData("encoder acceleration", Math.round(shooterAcceleration));
        opMode.telemetry.addData("targetSpeed", targetSpeed);
        opMode.telemetry.addData("Power scale value", shooterPower);
        opMode.telemetry.addData("BasePower", basePower);
        opMode.telemetry.addData("Modifier", shooterPowerModifier);
    }

    /** Experimental movement controller with a fixed turn command; unused by the V5 routes. */
    public void driveWithExperimentalTurn(
            double targetX, double targetY, double targetHeadingDegrees) {
        final double minVelSpeed = 15;
        double powerScale = 1;
        double turnScale = 1;

        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            double heading = pose.getHeading(AngleUnit.RADIANS);
            // Convert Pinpoint axes into the field coordinate convention.
            double currentX = -pose.getY(DistanceUnit.INCH);
            double currentY = pose.getX(DistanceUnit.INCH);

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);

            double headingError = 0;

            if (Math.abs(distance) < POSITION_TOLERANCE_INCHES
                    && Math.abs(headingError) < HEADING_TOLERANCE_DEGREES) {
                stopMotors();
                return;
            }

            if (opMode.gamepad1.right_trigger > 0) {
                stopMotors();
                return;
            }

            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);

            double robotX = deltaX * cosHeading + deltaY * sinHeading;
            double robotY = -deltaX * sinHeading + deltaY * cosHeading;

            double velocityX = -pinpoint.getVelY(DistanceUnit.INCH);
            double velocityY = pinpoint.getVelX(DistanceUnit.INCH);
            double speed = Math.hypot(velocityX, velocityY);

            if (speed <= minVelSpeed) {
                powerScale += 0.01;
            } else {
                powerScale = (-0.0004 * Math.pow(distance - 50, 2)) + 1;
                powerScale = Math.max(0.2, Math.min(powerScale, 1.0));
            }

            turnScale = 0.4;

            double turnPower = turnScale;

            double frontLeftPower = (robotY + robotX) * powerScale + turnPower;
            double frontRightPower = (robotY - robotX) * powerScale - turnPower;
            double backLeftPower = (robotY - robotX) * powerScale + turnPower;
            double backRightPower = (robotY + robotX) * powerScale - turnPower;

            double frontLeftPower2 = robotY + robotX + turnPower;
            double frontRightPower2 = robotY - robotX - turnPower;
            double backLeftPower2 = robotY - robotX + turnPower;
            double backRightPower2 = robotY + robotX - turnPower;

            double maxPower =
                    Math.max(
                            1.0,
                            Math.max(
                                    Math.max(Math.abs(frontLeftPower2), Math.abs(frontRightPower2)),
                                    Math.max(Math.abs(backLeftPower2), Math.abs(backRightPower2))));

            frontLeft.setPower(frontLeftPower / maxPower);
            frontRight.setPower(frontRightPower / maxPower);
            backLeft.setPower(backLeftPower / maxPower);
            backRight.setPower(backRightPower / maxPower);

            opMode.telemetry.addData("Error", headingError);
            opMode.telemetry.addData("heading", targetHeadingDegrees);
            opMode.telemetry.update();
            opMode.idle();
        }
        stopMotors();
    }

    /** Legacy translation-then-turn controller; unused by the V5 routes. */
    public void driveToPoseLegacy(
            double targetX,
            double targetY,
            double targetHeadingDegrees,
            boolean prepareShooter,
            boolean runIntake) {
        double i = 0;
        double powerScale = 1;
        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double heading = pose.getHeading(AngleUnit.RADIANS);
            // Convert Pinpoint axes into the field coordinate convention.
            double currentX = -pose.getY(DistanceUnit.INCH);
            double currentY = pose.getX(DistanceUnit.INCH);
            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);
            if (opMode.gamepad1.right_trigger > 0) {
                stopMotors();
                break;
            }
            if (Math.abs(distance) < POSITION_TOLERANCE_INCHES) {
                i++;
                if (i == 5) {
                    stopMotors();
                    break;
                }
            } else {
                i = 0;
            }
            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);

            double robotX = deltaX * cosHeading + deltaY * sinHeading;
            double robotY = -deltaX * sinHeading + deltaY * cosHeading;

            double velocityX = -pinpoint.getVelY(DistanceUnit.INCH);
            double velocityY = pinpoint.getVelX(DistanceUnit.INCH);
            double speed = Math.hypot(Math.abs(velocityX), Math.abs(velocityY));

            double minVelSpeed = 12;
            if (speed <= minVelSpeed) {
                powerScale = powerScale + 0.01;
            } else {
                powerScale = ((-0.0004) * Math.pow(distance - 50, 2)) + 1;
            }

            double frontLeftPower = (robotY + robotX);
            double frontRightPower = (robotY - robotX);
            double backLeftPower = (robotY - robotX);
            double backRightPower = (robotY + robotX);
            double maxMotorPower =
                    Math.max(
                            1.0,
                            Math.max(
                                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));
            frontLeft.setPower((frontLeftPower / maxMotorPower) * powerScale);
            frontRight.setPower((frontRightPower / maxMotorPower) * powerScale);
            backLeft.setPower((backLeftPower / maxMotorPower) * powerScale);
            backRight.setPower((backRightPower / maxMotorPower) * powerScale);

            opMode.idle();
        }
        stopMotors();

        if (prepareShooter) {
            setStoragePosition();
            leftShooter.setPower(0.55);
            rightShooter.setPower(0.55);
        }
        if (runIntake) {
            intakeMotor.setPower(-1);
            feedMotor.setPower(1);
        }

        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D turnPose = pinpoint.getPosition();
            double heading = -turnPose.getHeading(AngleUnit.DEGREES);
            double error = targetHeadingDegrees - heading;

            if (Math.abs(error) < HEADING_TOLERANCE_DEGREES) {
                break;
            }
            if (opMode.gamepad1.right_trigger > 0) {
                stopMotors();
                break;
            }

            double power = (error < 0) ? -powerScale : powerScale;

            frontLeft.setPower(power);
            backLeft.setPower(power);
            frontRight.setPower(-power);
            backRight.setPower(-power);
            opMode.telemetry.addData("Error", error);
            opMode.telemetry.addData("PowerScaling", powerScale);
            opMode.telemetry.addData("Heading", heading);
            opMode.telemetry.addData("Degrees", targetHeadingDegrees);
            opMode.telemetry.update();
            opMode.idle();
        }
        stopMotors();
    }

    /**
     * Drives to field x/y in inches and a clockwise-positive heading in degrees. Blocks until
     * position and heading tolerances are met, the right trigger is pressed, or the OpMode stops.
     * The intake can start within the configured target distance.
     */
    public void driveToPose(
            double targetX, double targetY, double targetHeadingDegrees, boolean runIntake) {
        double powerScale;
        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            double heading = -pose.getHeading(AngleUnit.RADIANS);
            // Convert Pinpoint axes into the field coordinate convention.
            double currentX = -pose.getY(DistanceUnit.INCH);
            double currentY = pose.getX(DistanceUnit.INCH);
            double velocityX = -pinpoint.getVelY(DistanceUnit.INCH);
            double velocityY = pinpoint.getVelX(DistanceUnit.INCH);
            double speed = Math.hypot(Math.abs(velocityX), Math.abs(velocityY));

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);
            double dirX = deltaX / distance;
            double dirY = deltaY / distance;

            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);

            double robotX = dirX * cosH - dirY * sinH;
            double robotY = dirX * sinH + dirY * cosH;

            powerScale = 0.0404292 * distance + 0.0297;

            double minVelocity = 12.5;
            double kVelBoost = 0.02;

            double velError = minVelocity - speed;
            if (velError > 0) {
                powerScale += kVelBoost * velError;
            }

            if (distance >= 24) {
                powerScale = 1;
            }
            powerScale = Math.max(powerScale, 0.1);

            robotX = robotX * powerScale;
            robotY = robotY * powerScale;

            if (distance < POSITION_TOLERANCE_INCHES && speed < 5) {
                robotX = 0;
                robotY = 0;
            }

            double headingDegrees = -pose.getHeading(AngleUnit.DEGREES);
            double error = targetHeadingDegrees - headingDegrees;

            double turnScale = 0.008 * Math.abs(error) + 0.18;
            turnScale = Math.min(1, turnScale);

            double turnPower = (error < 0) ? -turnScale : turnScale;

            if (Math.abs(error) < HEADING_TOLERANCE_DEGREES) {
                turnPower = 0;
            }

            if (distance < POSITION_TOLERANCE_INCHES
                    && Math.abs(error) < HEADING_TOLERANCE_DEGREES) {
                break;
            }
            if (opMode.gamepad1.right_trigger > 0) {
                stopMotors();
                break;
            }
            if (distance < INTAKE_START_DISTANCE_INCHES) {
                if (runIntake) {
                    intakeMotor.setPower(1);
                    feedMotor.setPower(-1);
                }
            }

            double denominator =
                    Math.max(Math.abs(robotY) + Math.abs(robotX) + Math.abs(turnPower), 1);
            double fl = (robotY + robotX + turnPower) / denominator;
            double bl = (robotY - robotX + turnPower) / denominator;
            double fr = (robotY - robotX - turnPower) / denominator;
            double br = (robotY + robotX - turnPower) / denominator;

            frontLeft.setPower(fl);
            frontRight.setPower(fr);
            backLeft.setPower(bl);
            backRight.setPower(br);

            opMode.telemetry.addData("Distance", distance);
            opMode.telemetry.addData("hypoVel", speed);
            opMode.telemetry.addData("Heading Error", error);
            opMode.telemetry.addData("RobotX", robotX);
            opMode.telemetry.addData("RobotY", robotY);
            opMode.telemetry.addData("TurnPower", turnPower);
            opMode.telemetry.addData("PowerScale", powerScale);
            opMode.telemetry.update();
            opMode.idle();
        }
        stopMotors();
    }

    /** Experimental position-recovery controller, followed by a heading adjustment. */
    public void returnToPose(double targetX, double targetY, double targetHeadingDegrees) {
        double powerScale;

        final double pinSetMinPower = 0.40;
        final double pinSetMaxPower = 1.0;
        final double decelerationDistance = 20.0;
        final double velocityDamping = 0.05;
        final double maxVelocity = 1.5;
        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double heading = pose.getHeading(AngleUnit.RADIANS);
            // Convert Pinpoint axes into the field coordinate convention.
            double currentX = -pose.getY(DistanceUnit.INCH);
            double currentY = pose.getX(DistanceUnit.INCH);
            double currentVelX = -pinpoint.getVelY(DistanceUnit.INCH);
            double currentVelY = pinpoint.getVelX(DistanceUnit.INCH);

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);

            if (Math.abs(distance) < POSITION_TOLERANCE_INCHES) {
                stopMotors();
                break;
            }

            if (opMode.gamepad1.right_trigger > 0) {
                stopMotors();
                break;
            }
            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);
            double robotX = deltaX * cosHeading + deltaY * sinHeading;
            double robotY = -deltaX * sinHeading + deltaY * cosHeading;

            double velocity = Math.hypot(currentVelX, currentVelY);

            // Blend distance, measured speed, and estimated arrival time to scale power.
            double distanceScale = distance / decelerationDistance;

            double timeToTarget = (velocity > 0.1) ? distance / velocity : 999;

            double velocityScale = 1.0 - (velocity / maxVelocity) * velocityDamping;

            velocityScale = Math.max(0.6, Math.min(velocityScale, 1.0));

            double timeScale = 1.0;
            if (timeToTarget < 0.3 && velocity > 5.0) {
                timeScale = 0.6;
            }

            powerScale =
                    pinSetMinPower
                            + (pinSetMaxPower - pinSetMinPower)
                                    * distanceScale
                                    * velocityScale
                                    * timeScale;

            if (distance < 2.0 && velocity > 8.0) {
                powerScale = pinSetMinPower * 1.5;
            }

            double frontLeftPower = (robotY + robotX);
            double frontRightPower = (robotY - robotX);
            double backLeftPower = (robotY - robotX);
            double backRightPower = (robotY + robotX);
            double maxMotorPower =
                    Math.max(
                            1.0,
                            Math.max(
                                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));
            frontLeft.setPower((frontLeftPower / maxMotorPower) * powerScale);
            frontRight.setPower((frontRightPower / maxMotorPower) * powerScale);
            backLeft.setPower((backLeftPower / maxMotorPower) * powerScale);
            backRight.setPower((backRightPower / maxMotorPower) * powerScale);

            opMode.telemetry.addData("PinSet Distance", "%.2f in", distance);
            opMode.telemetry.addData("Velocity", "%.2f in/s", velocity);
            opMode.telemetry.addData("Power Scale", "%.3f", powerScale);
            opMode.telemetry.addData("Time to Target", "%.2f s", timeToTarget);
            opMode.telemetry.update();

            opMode.idle();
        }
        stopMotors();

        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D turnPose = pinpoint.getPosition();
            double heading = -turnPose.getHeading(AngleUnit.DEGREES);
            double error = targetHeadingDegrees - heading;
            if (Math.abs(error) < HEADING_TOLERANCE_DEGREES) {
                break;
            }

            if (Math.abs(error) < 30) {
                powerScale = 0.3;
            } else {
                powerScale = 0.2;
            }

            double power = (error < 0) ? -powerScale : powerScale;
            frontLeft.setPower(power);
            backLeft.setPower(power);
            frontRight.setPower(-power);
            backRight.setPower(-power);
            opMode.telemetry.addData("Turn Error", error);
            opMode.telemetry.addData("PowerScaling", powerScale);
            opMode.telemetry.addData("Heading", heading);
            opMode.telemetry.update();
            opMode.idle();
        }
        stopMotors();
    }

    /** Sets a field position in inches with zero heading: Pinpoint x = field y, y = -field x. */
    public void setStartPose(double targetX, double targetY) {
        Pose2D startPose = new Pose2D(DistanceUnit.INCH, targetY, -targetX, AngleUnit.DEGREES, 0);
        pinpoint.setPosition(startPose);
    }

    /** Returns the distance in inches to the selected alliance's goal. */
    public double distanceToGoal() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        double currentX = -pose.getY(DistanceUnit.INCH);
        double currentY = pose.getX(DistanceUnit.INCH);

        double allianceSign = 1;
        if (!redAlliance) {
            allianceSign = -1;
        }

        double goalX = (72 - 6) * allianceSign;
        double goalY = 144 - 6;
        double deltaX = goalX - currentX;
        double deltaY = goalY - currentY;
        double goalDistance = Math.hypot(deltaX, deltaY);
        return goalDistance;
    }

    /** Runs collection until field x passes the alliance-side boundary at +/-50 inches. */
    public void collectBalls() {
        feedMotor.setPower(-1);

        while (opMode.opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            // Convert Pinpoint axes into the field coordinate convention.
            double currentX = -pose.getY(DistanceUnit.INCH);
            double power = 0.25;

            frontLeft.setPower(power);
            frontRight.setPower(power);
            backLeft.setPower(power);
            backRight.setPower(power);

            double direction = Math.signum(currentX);
            if (direction == -1) {
                if (currentX < -50) {
                    break;
                }
            }
            if (direction == 1) {
                if (currentX > 50) {
                    break;
                }
            }
            opMode.idle();
        }
        intakeMotor.setPower(0);
        feedMotor.setPower(0);
        stopMotors();
        setStoragePosition();
    }

    /** Reads the first Limelight fiducial for up to 250 ms, defaulting to tag 23. */
    public double readObeliskTag() {
        double tagId = 23;
        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.seconds() < 0.25) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                if (result.getFiducialResults() != null && !result.getFiducialResults().isEmpty()) {
                    LLResultTypes.FiducialResult fiducial = result.getFiducialResults().get(0);
                    tagId = fiducial.getFiducialId();
                    break;
                }
            }
        }
        return tagId;
    }

    /** Positions the mechanism servos for ball storage. */
    public void setStoragePosition() {
        storageServo1.setPosition(0.31);
        storageServo2.setPosition(1);
    }

    /** Positions the mechanism servos for the autonomous start. */
    public void setObeliskPosition() {
        storageServo1.setPosition(0.98);
        storageServo2.setPosition(1);
    }

    /** Experimental cubic Bezier follower; unused by the current autonomous routes. */
    public void followBezierCurve(CubicBezierCurve spline) {
        ArcLengthTable table = new ArcLengthTable(spline, 500);

        double s = 0;
        double minSpeed = 12;
        double maxSpeed = 60;

        ElapsedTime loopTimer = new ElapsedTime();
        loopTimer.reset();

        while (opMode.opModeIsActive()) {
            pinpoint.update();

            double dt = loopTimer.seconds();
            loopTimer.reset();

            double t = table.parameterAtDistance(s);

            Vector2D d = spline.getDerivative(t);
            double mag = Math.hypot(d.x, d.y);
            double dx = d.x / mag;
            double dy = d.y / mag;

            double velX = -pinpoint.getVelY(DistanceUnit.INCH);
            double velY = pinpoint.getVelX(DistanceUnit.INCH);

            double velCurve = velX * dx + velY * dy;
            velCurve = Math.max(minSpeed, Math.min(maxSpeed, velCurve));

            s += velCurve * dt;
            if (s >= table.totalLength) {
                break;
            }

            t = table.parameterAtDistance(s);

            double targetX = spline.getX(t);
            double targetY = spline.getY(t);
            double targetHeading = Math.toDegrees(Math.atan2(dy, dx));

            Pose2D pose = pinpoint.getPosition();

            double heading = -pose.getHeading(AngleUnit.RADIANS);
            // Convert Pinpoint axes into the field coordinate convention.
            double currentX = -pose.getY(DistanceUnit.INCH);
            double currentY = pose.getX(DistanceUnit.INCH);
            double velocityX = -pinpoint.getVelY(DistanceUnit.INCH);
            double velocityY = pinpoint.getVelX(DistanceUnit.INCH);
            double speed = Math.hypot(Math.abs(velocityX), Math.abs(velocityY));

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);
            double dirX = deltaX / distance;
            double dirY = deltaY / distance;

            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);

            double robotX = dirX * cosH - dirY * sinH;
            double robotY = dirX * sinH + dirY * cosH;

            double headingDegrees = -pose.getHeading(AngleUnit.DEGREES);
            double error = targetHeading - headingDegrees;

            double turnPower = (error < 0) ? -error : error;

            if (Math.abs(error) < HEADING_TOLERANCE_DEGREES) {
                turnPower = 0;
            }

            if (distance < POSITION_TOLERANCE_INCHES
                    && Math.abs(error) < HEADING_TOLERANCE_DEGREES) {
                break;
            }
            if (opMode.gamepad1.right_trigger > 0) {
                stopMotors();
                break;
            }

            double denominator =
                    Math.max(Math.abs(robotY) + Math.abs(robotX) + Math.abs(turnPower), 1);
            double fl = (robotY + robotX + turnPower) / denominator;
            double bl = (robotY - robotX + turnPower) / denominator;
            double fr = (robotY - robotX - turnPower) / denominator;
            double br = (robotY + robotX - turnPower) / denominator;

            frontLeft.setPower(fl);
            frontRight.setPower(fr);
            backLeft.setPower(bl);
            backRight.setPower(br);

            opMode.telemetry.addData("Distance", distance);
            opMode.telemetry.addData("hypoVel", speed);
            opMode.telemetry.addData("Heading Error", error);
            opMode.telemetry.addData("RobotX", robotX);
            opMode.telemetry.addData("RobotY", robotY);
            opMode.telemetry.addData("TurnPower", turnPower);
            opMode.telemetry.update();
            opMode.idle();
        }
    }
}

/** Cubic Bezier geometry evaluated with repeated linear interpolation. */
class CubicBezierCurve {
    private double x0, y0, x1, y1, x2, y2, x3, y3;

    CubicBezierCurve(
            double x0,
            double y0,
            double x1,
            double y1,
            double x2,
            double y2,
            double x3,
            double y3) {
        this.x0 = x0;
        this.y0 = y0;
        this.x1 = x1;
        this.y1 = y1;
        this.x2 = x2;
        this.y2 = y2;
        this.x3 = x3;
        this.y3 = y3;
    }

    double getX(double t) {
        double firstX = interpolate(t, x0, x1);
        double secondX = interpolate(t, x1, x2);
        double thirdX = interpolate(t, x2, x3);
        double firstInterpolatedX = interpolate(t, firstX, secondX);
        double secondInterpolatedX = interpolate(t, secondX, thirdX);
        double x = interpolate(t, firstInterpolatedX, secondInterpolatedX);
        return x;
    }

    double getY(double t) {
        double firstY = interpolate(t, y0, y1);
        double secondY = interpolate(t, y1, y2);
        double thirdY = interpolate(t, y2, y3);
        double firstInterpolatedY = interpolate(t, firstY, secondY);
        double secondInterpolatedY = interpolate(t, secondY, thirdY);
        double y = interpolate(t, firstInterpolatedY, secondInterpolatedY);
        return y;
    }

    Vector2D getDerivative(double t) {
        double ax = 3 * (x1 - x0);
        double bx = 3 * (x2 - x1);
        double cx = 3 * (x3 - x2);

        double dx = (1 - t) * (1 - t) * ax + 2 * (1 - t) * t * bx + t * t * cx;

        double ay = 3 * (y1 - y0);
        double by = 3 * (y2 - y1);
        double cy = 3 * (y3 - y2);

        double dy = (1 - t) * (1 - t) * ay + 2 * (1 - t) * t * by + t * t * cy;

        return new Vector2D(dx, dy);
    }

    private double interpolate(double t, double start, double end) {
        return ((1 - t) * start) + (t * end);
    }
}

/** Two-dimensional vector used by the experimental Bezier follower. */
class Vector2D {
    public final double x;
    public final double y;

    public Vector2D(double x, double y) {
        this.x = x;
        this.y = y;
    }
}

/** Sampled curve lengths with binary search and interpolation from distance to parameter. */
class ArcLengthTable {
    private final double[] tSamples;
    private final double[] sSamples;
    final double totalLength;

    ArcLengthTable(CubicBezierCurve spline, int samples) {
        tSamples = new double[samples + 1];
        sSamples = new double[samples + 1];

        double dt = 1.0 / samples;
        double s = 0;

        double prevX = spline.getX(0);
        double prevY = spline.getY(0);

        tSamples[0] = 0;
        sSamples[0] = 0;

        for (int i = 1; i <= samples; i++) {
            double t = i * dt;
            double x = spline.getX(t);
            double y = spline.getY(t);

            double ds = Math.hypot(x - prevX, y - prevY);
            s += ds;

            tSamples[i] = t;
            sSamples[i] = s;

            prevX = x;
            prevY = y;
        }

        totalLength = s;
    }

    double parameterAtDistance(double s) {
        if (s <= 0) {
            return 0;
        }
        if (s >= totalLength) {
            return 1;
        }

        int low = 0;
        int high = sSamples.length - 1;

        while (low <= high) {
            int mid = (low + high) / 2;

            if (sSamples[mid] < s) {
                low = mid + 1;
            } else {
                high = mid - 1;
            }
        }

        int i = Math.max(1, low);
        double s1 = sSamples[i - 1];
        double s2 = sSamples[i];
        double t1 = tSamples[i - 1];
        double t2 = tSamples[i];

        double ratio = (s - s1) / (s2 - s1);
        return t1 + ratio * (t2 - t1);
    }
}
