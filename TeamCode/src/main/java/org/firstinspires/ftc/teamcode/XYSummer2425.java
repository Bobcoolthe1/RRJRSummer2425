package org.firstinspires.ftc.teamcode;
import android.service.autofill.FillEventHistory;


import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

@TeleOp(name = "XYSummer2425", group = "2425-JR")
public class XYSummer2425 extends LinearOpMode {


    //Declarations
    private DcMotor backRight = null;
    private DcMotor backLeft = null;
    private DcMotor frontRight = null;
    private DcMotor frontLeft = null;
    private MecanumDrive drive;
    private Limelight3A limelight;
    private Servo camera = null;
    private IMU imu = null;

    private void Cords(double targetX, double targetY) {
        final long startTime = System.currentTimeMillis();

        // PID gains
        final double kP = 0.06;  // Adjust as needed
        final double minPower = 0.15;

        while (opModeIsActive() && System.currentTimeMillis() - startTime < 10000) {

            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double currentX = -pose.position.y;
            double currentY = pose.position.x;

            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);

            if (distance < 0.15) {
                Spin(0);
                break;
            }
            double powerScale = (distance < 5 ) ?  0.2: 1;

            // Rotate to robot frame
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            double robotX = deltaX * cos + deltaY * sin;
            double robotY = -deltaX * sin + deltaY * cos;

            // Motor powers
            double frontLeftPower  = (robotY + robotX) * powerScale;
            double frontRightPower = (robotY - robotX) * powerScale;
            double backLeftPower   = (robotY - robotX) * powerScale;
            double backRightPower  = (robotY + robotX) * powerScale;

            // Normalize
            double maxPower = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
            ));
            frontLeft.setPower(frontLeftPower / maxPower);
            frontRight.setPower(frontRightPower / maxPower);
            backLeft.setPower(backLeftPower / maxPower);
            backRight.setPower(backRightPower / maxPower);

            telemetry.addData("Distance", "%.2f", distance);
            telemetry.update();

            idle();
        }

        stopMotors();
    }
    private void Spin(double degree) {
        double tolerance = 1; // Degrees of acceptable error
        long startTime = System.currentTimeMillis();
        long timeout = 5000; // 5 seconds max

        while (opModeIsActive() && System.currentTimeMillis() - startTime < timeout) {

            double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double error = degree - currentHeading;

            if (Math.abs(error) < tolerance) break;

            double power = (error < 0) ? 0.2 : -0.2;

            // Apply spin power
            frontLeft.setPower(power);
            backLeft.setPower(power);
            frontRight.setPower(-power);
            backRight.setPower(-power);

            // Optional: adjust camera servo
            double campos = 0.003624 * currentHeading + 0.4907;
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
    @Override
    public void runOpMode() {
        // Initialize drive motors
        backLeft = hardwareMap.get(DcMotor.class, "BL");
        backRight = hardwareMap.get(DcMotor.class, "BR");
        frontLeft = hardwareMap.get(DcMotor.class, "FL");
        frontRight = hardwareMap.get(DcMotor.class, "FR");

        // Camera
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        // Initialize IMU with orientation parameters
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        IMU.Parameters parameters = new IMU.Parameters(orientationOnRobot);
        imu.initialize(parameters);

        telemetry.addData("Status", "IMU Initialized");
        telemetry.update();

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

        if (opModeIsActive()) {

            Cords(-10,40);

            // -90 ,0.82
            //  90,0.162
            // -180, 0.49

            while(opModeIsActive()){
                drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();
                telemetry.addData("X", -pose.position.y);
                telemetry.addData("Y", -pose.position.x);
                telemetry.update();

            }


        }
    }
}

