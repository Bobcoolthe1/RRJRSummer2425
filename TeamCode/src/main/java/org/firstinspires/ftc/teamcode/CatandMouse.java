package org.firstinspires.ftc.teamcode;
import android.service.autofill.FillEventHistory;


import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLFieldMap;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/*
READ ALL OF THIS:
-For this Auto make sure to find all the TODOs and edit eh numbers based on your robot.
-For Road Runner watch this video. https://www.youtube.com/watch?v=x4WbBeTiCPg&t=405s . It will
tell you everthing you need to do to get Road Runner working for your robot.
IMPORTANT: Make sure to find all the TODOs and complete or your robot will NOT work
(on the left of the screen on android studios where there are 3 dots press on that and the button labaled TODOs press that to make sure you have found everything)

Sincerly, Jr Krawiec
 */

@TeleOp(name = "CatandMouse", group = "2425-JR")
public class CatandMouse extends LinearOpMode {


    //Declarations
    private DcMotor backRight = null;
    private DcMotor backLeft = null;
    private DcMotor frontRight = null;
    private DcMotor frontLeft = null;
    private MecanumDrive drive;
    private Limelight3A limelight;
    private Servo camera = null;
    private IMU imu = null;
    private VoltageSensor voltageSensor = null;


    //TODO: These are motors and servos used for the 24-25 9853 robot. You prob want to change
    private DcMotor SlideLeft = null;
    private DcMotor SlideRight = null;
    private CRServo intakeFront = null;
    private CRServo intakeBack = null;
    private Servo Bucket = null;
    private Servo Wrist = null;
    private Servo LWrist = null;
    private DcMotor bar = null;
    private Servo ITR = null;
    private TouchSensor LeftSensor = null;
    private TouchSensor RightSensor = null;

    //Numbers
    double AddAngle = 0;
    double AddX = 0;
    double AddY = 0;
    double currentX = 0;
    double currentY = 0;
    double heading = 0;


    //Ballons
    boolean Centric = true;


    private void Cords(double targetX, double targetY, double AngleDegrees, boolean Action, int Actionnumber) {

        final long startTime = System.currentTimeMillis();
        final double angleTolerance = Math.toRadians(1);       // within ±3° heading
        final double positionTolerance = 1;                  // within 1 Inch of target
        final double targetHeading = -Math.toRadians(AngleDegrees);

        while (opModeIsActive() && System.currentTimeMillis() - startTime < 7500) {

            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            //Don't question it.
            double encoderX = -pose.position.y + AddX;
            double encoderY = pose.position.x + AddY;

            double llx, lly;
            if (limelight.getLatestResult() != null && limelight.getLatestResult().getBotpose() != null) {
                llx = limelight.getLatestResult().getBotpose().getPosition().x;
                lly = limelight.getLatestResult().getBotpose().getPosition().y;
            } else {
                llx = encoderX;
                lly = encoderY;
            }

            currentX = (llx + encoderX) / 2.0;
            currentY = (lly + encoderY) / 2.0;

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);

            heading = (pose.heading.log() + imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS))/2 + AddAngle;
            double headingError = AngleNorm(heading - targetHeading);

            if (Math.abs(distance) < positionTolerance && Math.abs(headingError) < angleTolerance) {
                stopMotors();
                return;
            }
            if(gamepad1.right_trigger > 0){
                stopMotors();
                return;
            }



            double headingkP = 1.75;
            double rotationCorrection = headingkP * headingError;
            if (Math.abs(headingError) < angleTolerance) {
                rotationCorrection = 0;
            }


            //TODO: You need to change both kP's based on how far your robot is over shooting the target. {Lower means less speed i think :( }.
            //TODO: Then when everything is working write the voltage in the "WORKINGVOLTAGE" of when the robot worked with the kP's.
            //FYI this is confusing so youo might want to just redo this part of the code about the power scaling
            double WORKINGVOLTAGE = 12.80;
            //WORKING AT 12.80 voltage
            //TODO: also after all the voltage stuff figure out the pow. GOOD LUCK. im so cooked
            double Voltage = Math.pow((WORKINGVOLTAGE / voltageSensor.getVoltage()),-40);
            double minPowerScale = 0;
            double maxPowerScale = 1.0;
            double kP = 0.004;
            double powerScale = Math.max(minPowerScale, Math.min(distance * kP * Voltage, maxPowerScale));

            /*
            // Constants
            double MAX_POWER = 1.0;
            double MIN_POWER = 0.2;
            double DECAY_RATE = 0.01;
            double nominalVoltage = 12.0;

            double powerScale = DECAY_RATE * Math.abs(distance);
            powerScale = Math.max(MIN_POWER, Math.min(powerScale, MAX_POWER));

            double currentVoltage = voltageSensor.getVoltage();
            double voltageCompensationFactor = nominalVoltage / currentVoltage;
            powerScale *= voltageCompensationFactor;

             */


            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);

            double robotX = deltaX * cosHeading + deltaY * sinHeading;
            double robotY = -deltaX * sinHeading + deltaY * cosHeading;

            double frontLeftPower  = ((robotY + robotX) * powerScale + rotationCorrection);
            double frontRightPower = ((robotY - robotX) * powerScale - rotationCorrection);
            double backLeftPower   = ((robotY - robotX) * powerScale + rotationCorrection);
            double backRightPower  = ((robotY + robotX) * powerScale - rotationCorrection);

            double maxPower = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
            ));

            frontLeft.setPower(frontLeftPower / maxPower);
            frontRight.setPower(frontRightPower / maxPower);
            backLeft.setPower(backLeftPower / maxPower);
            backRight.setPower(backRightPower / maxPower);

            telemetry.addData("Dis", distance);
            telemetry.addData("Heading-Error", -Math.toDegrees(headingError));
            telemetry.addData("RotationCorrection", rotationCorrection);
            telemetry.addData("powerScale",powerScale);
            telemetry.update();

            idle();
        }
        stopMotors();

        if(Action){
            Actionnumber = Math.max(1, Math.min(Actionnumber, 3));
            if (Actionnumber == 1){
                Intake();
            }
            if (Actionnumber == 2){
                Outtake();
            }
            if (Actionnumber == 3){
                Findblock();
            }
        }
    }
    private double AngleNorm(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
    private void Findblock() {
        // Set pipeline (no need to repeat this constantly unless you're switching often)
        limelight.pipelineSwitch(1);
        limelight.reloadPipeline();

        double tx = 0;
        double ty = 0;
        double ta = 0;

        // Loop until a valid result is found
        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                tx = result.getTx();
                ty = result.getTy();
                ta = result.getTa();
                telemetry.addData("Target", "tx: %.2f, ty: %.2f", tx, ty);
                break;
            } else {
                telemetry.addLine("No block detected. Searching...");
            }
            telemetry.update();
        }


        double distance = (-8) / Math.tan(Math.toRadians(ty));


        double Yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double angleRadians = Math.toRadians(Yaw + tx);

        double deltaX = distance * Math.cos(angleRadians);
        double deltaY = distance * Math.sin(angleRadians);

        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        double currentX = -pose.position.y;
        double currentY = pose.position.x;

        double targetX = currentX + deltaX;
        double targetY = currentY + deltaY;

        while (opModeIsActive()) {
            telemetry.addData("Target X", targetX);
            telemetry.addData("Target Y", targetY);
            telemetry.addData("Distance (in)", distance);
            telemetry.addData("Angle Degrees",angleRadians);
            telemetry.update();
        }
        //Cords(targetX,targetY);
    }
    private void hardReset(double KnownX, double KnownY, double KnownAngle) {

        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        AddX = KnownX + pose.position.y;
        AddY = KnownY - pose.position.x;

        AddAngle = -Math.toRadians(KnownAngle - (Math.toDegrees(pose.heading.log()) + imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES))/2);

    }
    private void Barmove(int targetPosition) {
        //TODO: This is a helper function to the intake/outake you prob dont need for your robot.
        bar.setTargetPosition(targetPosition);
        bar.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bar.setPower(1);
    }
    private void IntakeWheels(double power) {
        //TODO: This is a helper function to the intake/outake you prob dont need for your robot.
        intakeFront.setPower(power * -1);
        intakeBack.setPower(power);
    }
    private void Slidesmove(int targetPosition, double power) {
        //TODO: This is a helper function to the intake/outake you prob dont need for your robot.
        SlideLeft.setTargetPosition(targetPosition);
        SlideRight.setTargetPosition(targetPosition);
        SlideLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        SlideRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        SlideLeft.setPower(power);
        SlideRight.setPower(power);
    }
    private void Intake(){
        //TODO: This is Example code from 24-25 9853 robot. Change this out with your robots Intake
        LWrist.setPosition(0.75);
        timir(0.7);

        Wrist.setPosition(0.2);
        IntakeWheels(-1);
        timir(0.5);

        Barmove(275);
        timir(0.5);

        Barmove(300);
        timir(0.75);

        IntakeWheels(0);
        Barmove(-50);
        Wrist.setPosition(0.54);
        timir(0.5);

        LWrist.setPosition(0);

        if (bar.getCurrentPosition() < -10) {
            bar.setPower(0);
            bar.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            bar.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        timir(1);

        IntakeWheels(1);
        timir(0.75);

        IntakeWheels(0);
        Barmove(100);
        timir(0.5);

        LWrist.setPosition(0.75);
        timir(0.7);

        Wrist.setPosition(0.2);
    }
    private void Outtake(){
        //TODO: This is Example code from 24-25 9853 robot. Change this out with your robots Intake
        Slidesmove(5150, 1.0); // Raise slides to position 5150 at full power
        timir(3);              // Wait for slides to reach position

        Bucket.setPosition(0.4); // Open bucket to deposit
        sleep(1000);             // Wait 1 second for deposit

        Bucket.setPosition(0.8); // Close bucket partially
        Slidesmove(-200, 0.75);  // Lower slides slightly
        timir(1);                // Wait 1 second

        // If either slide limit sensor is pressed, reset slide encoders and stop slides
        if (LeftSensor.isPressed() || RightSensor.isPressed()) {
            SlideLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            SlideLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            SlideLeft.setPower(0);

            SlideRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            SlideRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            SlideRight.setPower(0);

            Bucket.setPosition(1); // Fully close bucket
        }
        timir(3); // Wait 3 seconds
    }
    private void Spin(double targetdegree) {
        double tolerance = 1; // Degrees of acceptable error
        long startTime = System.currentTimeMillis();
        long timeout = 5000; // 5 seconds max

        while (opModeIsActive() && System.currentTimeMillis() - startTime < timeout) {

            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double heading =  (pose.heading.log() + imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS))/2 + AddAngle;
            double error = targetdegree - heading;

            if (Math.abs(error) < tolerance) break;

            double power = (error < 0) ? 0.2 : -0.2;

            // Apply spin power
            frontLeft.setPower(power);
            backLeft.setPower(power);
            frontRight.setPower(-power);
            backRight.setPower(-power);

            // Optional: adjust camera servo
            double campos = 0.003624 * heading + 0.4907;
            camera.setPosition(Math.max(0, Math.min(1, campos)));

            idle();
        }


        stopMotors(); // Stop all motors
    }
    private void stopMotors() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
    }
    private void timir(double time) {
        ElapsedTime timer3 = new ElapsedTime();
        while (opModeIsActive() && timer3.seconds() < time) {
            telemetry.addData("Timer Status", "Running");
            telemetry.update();
        }
    }
    public double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    @Override
    public void runOpMode() {
        // Initialize drive motors
        backLeft = hardwareMap.get(DcMotor.class, "BL");
        backRight = hardwareMap.get(DcMotor.class, "BR");
        frontLeft = hardwareMap.get(DcMotor.class, "FL");
        frontRight = hardwareMap.get(DcMotor.class, "FR");

        // Camera
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100); // Poll 100 times per second
        limelight.start();

        // Initialize IMU with orientation parameters
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        IMU.Parameters parameters = new IMU.Parameters(orientationOnRobot);
        imu.initialize(parameters);
        sleep(500);
        imu.resetYaw();
        telemetry.addData("Status", "IMU Initialized");
        telemetry.update();

        //Voltage Senor
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Set direction of motors
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Servo
        camera = hardwareMap.get(Servo.class, "camera");

        //RoadRunner
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, Math.toRadians(0)));

        waitForStart();

        while (opModeIsActive()) {
            // Update robot pose
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();

            // Limelight target variables
            double tx = 0;
            double ty = 0;
            double ta = 0;

            // Get valid Limelight result
            while (opModeIsActive()) {
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid()) {
                    tx = result.getTx();
                    ty = result.getTy();
                    ta = result.getTa();
                    telemetry.addData("Target", "tx: %.2f, ty: %.2f", tx, ty);
                    break;
                } else {
                    telemetry.addLine("No block detected. Searching...");
                }
                telemetry.update();
            }

            // Estimate distance using vertical angle (ty)
            double distance = (-8) / Math.tan(Math.toRadians(ty));

            // Clamp distance to valid range
            if (distance < 12 || distance > 26) {
                distance = 0;
            }

            // Desired approach distance
            double desiredDistance = 18;
            double movement = Math.abs(desiredDistance - Math.abs(distance));

            //ANGLE
            double imuYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double rrHeading = pose.heading.log();
            double averageHeading = (rrHeading + imuYaw) / 2 + AddAngle;
            double cameraPosition = camera.getPosition();
            double limelightCorrection = tx;
            double convertedCamera = (cameraPosition - 0.4907) / 0.003624;

            // Total angle to target
            double totalAngle = Math.toRadians(averageHeading + convertedCamera + limelightCorrection);

            // Calculate movement vector
            double deltaX = movement * Math.cos(totalAngle);
            double deltaY = movement * Math.sin(totalAngle);

            // Convert pose to field coordinates
            double currentX = -pose.position.y;
            double currentY = pose.position.x;

            // Compute target position
            double targetX = currentX + deltaX;
            double targetY = currentY + deltaY;

            // Clamp target coordinates to field bounds
            double clampedX = clamp(targetX, -26, 26);
            double clampedY = clamp(targetY, -26, 26);

            // Move to target coordinates
            Cords(clampedX, clampedY, 0, false, 0);

            // Adjust camera if target is off-center
            double cameraAdjustment = 0;
            if (Math.abs(tx) > 3) {
                cameraAdjustment = (tx > 0) ? -0.1 : 0.1;
                camera.setPosition(cameraPosition + cameraAdjustment);
            }
        }

    }
}

