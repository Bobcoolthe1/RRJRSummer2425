package org.firstinspires.ftc.teamcode;

import android.system.Os;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "TeleOpDecode", group = "JR")
public class TeleOpDecode extends LinearOpMode {

    //Declarations
    private MecanumDrive drive;
    private DcMotor backRight = null;
    private DcMotor backLeft = null;
    private DcMotor frontRight = null;
    private DcMotor frontLeft = null;
    private DcMotor OR = null;
    private DcMotor OL = null;
    private DcMotor IM1 = null;
    private DcMotor IM2 = null;
    private Servo OS = null;
    private IMU imu = null;
    private VoltageSensor voltageSensor = null;
    private boolean Centric = false;
    private void Outake (double Power){
        IM1.setPower(-0.1);
        IM2.setPower(0);
        OR.setPower(-Power);
        OL.setPower(Power);
        OS.setPosition(0);
        timir(0.6);
        for (int i = 1; i <= 3; i++) {
            OS.setPosition(0.13); // up
            timir(0.5);
            OS.setPosition(0.33); // fire
            timir(0.25);
            OS.setPosition(0); // down
            if(i == 1 || i == 2) {
                timir(1.5);
            }
        }
        OR.setPower(0);
        OL.setPower(0);
    }
    private void timir(double time) {
        ElapsedTime timer3 = new ElapsedTime();
        while (opModeIsActive() && timer3.seconds() < time) {
            telemetry.addData("TIMEERRRRRRRRR","-Jr");
        }
    }
    private double degree() {
        double totalheading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        return -totalheading;
    }
    @Override
    public void runOpMode() {
        backLeft = hardwareMap.get(DcMotor.class, "BL");
        backRight = hardwareMap.get(DcMotor.class, "BR");
        frontLeft = hardwareMap.get(DcMotor.class, "FL");
        frontRight = hardwareMap.get(DcMotor.class, "FR");
        OL = hardwareMap.get(DcMotor.class, "OL");
        OR = hardwareMap.get(DcMotor.class, "OR");
        IM1 = hardwareMap.get(DcMotor.class, "IM1");
        IM2 = hardwareMap.get(DcMotor.class, "IM2");
        OS = hardwareMap.get(Servo.class, "IS");
        OS.setPosition(0);
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        IMU.Parameters parameters = new IMU.Parameters(orientationOnRobot);
        imu.initialize(parameters);
        sleep(600);
        imu.resetYaw();
        telemetry.addData("Status", "IMU Initialized");
        telemetry.update();
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, Math.toRadians(0)));
        telemetry.addData("Status", "Ready to start");
        telemetry.update();

        double outTakePower = 0.50;
        boolean outTakePowerChanged = false;

        waitForStart();

        while (opModeIsActive()) {

            double LM = 1;
            if(gamepad1.dpad_left){
                LM = 4;
            }
            if(gamepad1.dpad_right){
                LM =1;
            }
            // Standard mecanum drive using gamepad1
            double y = (-gamepad1.left_stick_y + -gamepad2.left_stick_y) / LM; // Forward/back
            double x = (gamepad1.left_stick_x + gamepad2.left_stick_x) / LM;  // Strafe
            double rx = (gamepad1.right_stick_x + gamepad2.right_stick_x) / 2; // Turn

            // Mode switch: flip between field-centric and robot-centric
            if (gamepad1.left_bumper) Centric = true;
            if (gamepad1.right_bumper) Centric = false;
            if (Centric) {
                // Apply field-centric transformation
                double cos = Math.cos(Math.toRadians(degree()));
                double sin = Math.sin(Math.toRadians(degree()));
                double tempX = x * cos - y * sin;
                double tempY = x * sin + y * cos;
                x = tempX;
                y = tempY;
            }

            // Mecanum motor calculations
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            outTakePower = -0.0393701 * (voltageSensor.getVoltage()) + 0.997244;
            if(gamepad1.dpad_up & !outTakePowerChanged){
                outTakePower+=0.01;
                outTakePowerChanged = true;
            }
            if(gamepad1.dpad_down & !outTakePowerChanged){
                outTakePower-=0.01;
                outTakePowerChanged = true;
            }
            if(!gamepad1.dpad_down & !gamepad1.dpad_up){
                outTakePowerChanged = false;
            }
            if(gamepad1.b || gamepad2.b) {
                Outake(outTakePower);
            }

            if(gamepad1.a || gamepad2.a){
                while(opModeIsActive()) {
                    double heading = degree();
                    double error = -121 - heading;
                    if (Math.abs(error) < 2) break;
                    double voltageScale = voltageSensor.getVoltage() / 14.0;
                    double numberPower = (Math.abs(error) < 15) ? 0.2 : 0.4;
                    if (Math.abs(error) < 5) {
                        numberPower = 0.1;
                    }
                    double power = (error < 0) ? -numberPower / voltageScale : numberPower / voltageScale;
                    frontLeft.setPower(power);
                    backLeft.setPower(power);
                    frontRight.setPower(-power);
                    backRight.setPower(-power);
                    if(gamepad1.right_trigger > 0 || gamepad2.right_trigger > 0){
                        break;
                    }
                }
            }

            if(gamepad1.x || gamepad2.x){
                IM1.setPower(0.6);
                IM2.setPower(0.6);
            }
            if(gamepad1.y || gamepad2.y){
                IM1.setPower(0);
                IM2.setPower(0);
            }

            //-121
            telemetry.addData("OutTake Power", outTakePower);
            telemetry.update();
            idle();
        }
    }
}
