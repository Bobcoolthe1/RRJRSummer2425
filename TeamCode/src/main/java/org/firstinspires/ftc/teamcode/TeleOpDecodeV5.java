package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayList;

/** Driver control with encoder-feedback shooting and preset field navigation. */
@TeleOp(name = "TeleOpDecodeV5", group = "JR")
public class TeleOpDecodeV5 extends LinearOpMode {
    private static final double ACCELERATION_SMOOTHING = 0.4;

    private RobotCords robot;
    private Limelight3A limelight;
    private DcMotor backRight;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor frontLeft;
    private DcMotor leftShooter;
    private DcMotor rightShooter;
    private DcMotor intakeMotor;
    private DcMotor feedMotor;
    private Servo feedServo;
    private Servo storageServo1;
    private Servo storageServo2;
    private double shooterPower = 0.5;

    private double targetSpeed = 700;
    private boolean poseRestored = false;
    private boolean modifierButtonHeld = false;
    private boolean intakeEnabled = false;
    private boolean intakeButtonWasPressed = false;
    private boolean leftStickTranslation = false;
    private boolean layoutButtonWasPressed = false;
    private double shooterPowerModifier = 1;
    private double basePower = 0.5;
    private double measuredShooterSpeed = 0;
    private double estimatedShooterSpeed = 0;
    private double shooterAcceleration = 0;
    private int shotsRemaining = 1;
    private boolean redAlliance = true;
    private final double[] velocitySamples = new double[26];
    private final double[] sampleIntervals = new double[26];

    private double filteredAcceleration = 0.0;

    private enum OuttakeState {
        IDLE,
        SPIN_UP,
        AWAIT_SHOT,
        SHOOT,
        WAIT_AFTER_SHOT
    }

    private final ElapsedTime outtakeTimer = new ElapsedTime();
    private OuttakeState outtakeState = OuttakeState.IDLE;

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

    /** Advances one shooter state without waiting inside the state handler. */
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
                feedMotor.setPower(-0.4);
                if (estimatedShooterSpeed >= targetSpeed && outtakeTimer.milliseconds() >= 300) {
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
        }
    }

    @Override
    public void runOpMode() {
        backLeft = hardwareMap.get(DcMotor.class, "BL");
        backRight = hardwareMap.get(DcMotor.class, "BR");
        frontLeft = hardwareMap.get(DcMotor.class, "FL");
        frontRight = hardwareMap.get(DcMotor.class, "FR");
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightShooter = hardwareMap.get(DcMotor.class, "OR");
        leftShooter = hardwareMap.get(DcMotor.class, "OL");
        intakeMotor = hardwareMap.get(DcMotor.class, "IM");
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedMotor = hardwareMap.get(DcMotor.class, "IM2");
        feedMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        feedServo = hardwareMap.get(Servo.class, "OS");
        storageServo1 = hardwareMap.get(Servo.class, "CS1");
        storageServo2 = hardwareMap.get(Servo.class, "CS2");
        rightShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightShooter.setDirection(DcMotor.Direction.REVERSE);
        leftShooter.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        boolean preSpinButtonHeld = false;

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "OP");
        pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        telemetry.setMsTransmissionInterval(50);
        ElapsedTime tickTimer = new ElapsedTime();

        robot =
                new RobotCords(
                        this,
                        frontLeft,
                        frontRight,
                        backLeft,
                        backRight,
                        intakeMotor,
                        feedMotor,
                        leftShooter,
                        rightShooter,
                        feedServo,
                        pinpoint,
                        storageServo1,
                        storageServo2,
                        limelight,
                        redAlliance);

        waitForStart();
        tickTimer.reset();

        while (opModeIsActive()) {
            // Restore the pose once, after autonomous has saved it.
            if (!poseRestored) {
                SharedPreferences prefs =
                        hardwareMap.appContext.getSharedPreferences(
                                "FTCData", Context.MODE_PRIVATE);
                double opXStart = prefs.getFloat("X", 0f);
                double opYStart = prefs.getFloat("Y", 0f);
                double opHeadingStart = prefs.getFloat("Heading", 0f);
                Pose2D startPose =
                        new Pose2D(
                                DistanceUnit.INCH,
                                opYStart,
                                -opXStart,
                                AngleUnit.DEGREES,
                                opHeadingStart);
                pinpoint.setPosition(startPose);
                poseRestored = true;
            }

            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            // Back switches stick layouts; both layouts drive relative to the robot.
            double y, x, rx;
            boolean layoutButtonPressed = (gamepad1.back);
            if (layoutButtonPressed && !layoutButtonWasPressed) {
                leftStickTranslation = !leftStickTranslation;
            }
            if (leftStickTranslation) {
                y = (-gamepad1.left_stick_y);
                x = (gamepad1.left_stick_x);
                rx = (gamepad1.right_stick_x) / 2;
            } else {
                y = (-gamepad1.right_stick_y);
                x = (gamepad1.right_stick_x);
                rx = (gamepad1.left_stick_x);
            }
            layoutButtonWasPressed = layoutButtonPressed;

            // These navigation calls block the driver loop until completion or interruption.
            if (gamepad1.left_trigger > 0) {
                if (gamepad1.dpad_right) {
                    if (!redAlliance) {
                        robot.driveToPose(-28.3, 104, 43, false);
                    } else {
                        robot.driveToPose(30.7, 96.8, 137, false);
                    }
                }
                if (gamepad1.dpad_up) {
                    if (!redAlliance) {
                        robot.driveToPose(-14, 123, 17.5, false);
                    } else {
                        robot.driveToPose(14, 123, 173.5, false);
                    }
                }
                if (gamepad1.dpad_down) {
                    if (!redAlliance) {
                        robot.driveToPose(33.8, 32.2, 0, false);
                    } else {
                        robot.driveToPose(-33.8, 32.2, 0, false);
                    }
                }
                if (gamepad1.dpad_left) {
                    if (!redAlliance) {
                        robot.driveToPose(-8.8, 13.3, 67, false);
                    } else {
                        robot.driveToPose(8.8, 13.3, 113, false);
                    }
                }
            }

            // Normalize the combined translation and rotation commands.
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;
            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            double totalVelocity = 0;
            for (int i = 1; i < velocitySamples.length; i++) {
                totalVelocity += velocitySamples[i];
            }

            double sampleWindowSeconds = 0;
            for (int i = 1; i < sampleIntervals.length; i++) {
                sampleWindowSeconds += sampleIntervals[i];
            }

            shooterAcceleration = estimateShooterAcceleration();

            double goalDistance = robot.distanceToGoal();
            measuredShooterSpeed = totalVelocity / (velocitySamples.length - 1);
            // Extrapolate from the window average toward the current shooter speed.
            estimatedShooterSpeed =
                    measuredShooterSpeed + shooterAcceleration * sampleWindowSeconds / 2;

            // Goal distance is in inches; target speed is in encoder ticks/second.
            targetSpeed = 663 + -0.812 * goalDistance + 0.0189 * Math.pow(goalDistance, 2);
            basePower = 0.0967 + 0.000379 * targetSpeed + 0.000000238 * Math.pow(targetSpeed, 2);
            shooterPower =
                    Math.min(
                            basePower * shooterPowerModifier
                                    + 0.002 * (targetSpeed - estimatedShooterSpeed),
                            0.85);

            boolean intakeButtonPressed = gamepad1.right_bumper;
            if (intakeButtonPressed && !intakeButtonWasPressed) {
                intakeEnabled = !intakeEnabled;
            }
            if (intakeEnabled) {
                intakeMotor.setPower(1);
                feedMotor.setPower(-1);
            } else {
                intakeMotor.setPower(0);
                feedMotor.setPower(0);
            }
            intakeButtonWasPressed = intakeButtonPressed;

            // Change pre-spin mode only on a new bumper press.
            if (gamepad1.left_bumper && !preSpinButtonHeld) {
                if (outtakeState == OuttakeState.IDLE || outtakeState == OuttakeState.SPIN_UP) {
                    if (outtakeState == OuttakeState.SPIN_UP) {
                        outtakeState = OuttakeState.IDLE;
                    } else if (outtakeState == OuttakeState.IDLE) {
                        outtakeState = OuttakeState.SPIN_UP;
                    }
                }
                preSpinButtonHeld = true;
            }
            if (!gamepad1.left_bumper) {
                preSpinButtonHeld = false;
            }

            if (gamepad2.dpad_up) {
                redAlliance = true;
                robot.redAlliance = true;
            }
            if (gamepad2.dpad_down) {
                redAlliance = false;
                robot.redAlliance = false;
            }

            if (outtakeState == OuttakeState.IDLE || outtakeState == OuttakeState.SPIN_UP) {
                if (gamepad1.a) {
                    shotsRemaining = 1;
                    outtakeState = OuttakeState.AWAIT_SHOT;
                }

                if (gamepad1.b) {
                    shotsRemaining = 3;
                    outtakeState = OuttakeState.AWAIT_SHOT;
                }
            }

            if (gamepad1.x) {
                double allianceSign = 1;
                if (!redAlliance) {
                    allianceSign = -1;
                }
                robot.setStartPose(14.25 * allianceSign, 8.75);
            }

            if (gamepad2.dpad_right && !modifierButtonHeld) {
                shooterPowerModifier += 0.025;

                modifierButtonHeld = true;
            }
            if (gamepad2.dpad_left && !modifierButtonHeld) {
                shooterPowerModifier -= 0.025;

                modifierButtonHeld = true;
            }
            if (!gamepad2.dpad_right && !gamepad2.dpad_left) {
                modifierButtonHeld = false;
            }

            // Shift the rolling sample buffers; index 0 retains the previous reading/time.
            for (int i = sampleIntervals.length - 2; i > 0; i--) {
                sampleIntervals[i + 1] = sampleIntervals[i];
            }

            sampleIntervals[1] = (tickTimer.seconds() - sampleIntervals[0]);
            sampleIntervals[0] = tickTimer.seconds();

            for (int i = velocitySamples.length - 2; i > 0; i--) {
                velocitySamples[i + 1] = velocitySamples[i];
            }

            double vel =
                    (leftShooter.getCurrentPosition() - velocitySamples[0]) / (sampleIntervals[1]);
            velocitySamples[1] = vel;
            velocitySamples[0] = leftShooter.getCurrentPosition();
            updateOuttake();

            telemetry.addData("encoder speed", Math.round(measuredShooterSpeed));
            telemetry.addData("calc speed", Math.round(estimatedShooterSpeed));
            telemetry.addData("encoder acceleration", Math.round(shooterAcceleration));
            telemetry.addData("targetSpeed", targetSpeed);
            telemetry.addData("Power scale value", shooterPower);

            telemetry.addData("Modifier", shooterPowerModifier);
            telemetry.addData("Distance", goalDistance);
            telemetry.addData("X", -pose.getY(DistanceUnit.INCH));
            telemetry.addData("Y", pose.getX(DistanceUnit.INCH));
            telemetry.addData("heading", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Red", redAlliance);
            telemetry.update();
            idle();
        }
    }
}
