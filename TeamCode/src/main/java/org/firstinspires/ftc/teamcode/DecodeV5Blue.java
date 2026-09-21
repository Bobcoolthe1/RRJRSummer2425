package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Blue alliance multi-cycle collection and shooting route. Saves the final pose for TeleOp. */
@Autonomous(name = "DecodeV5Blue", group = "JR")
public class DecodeV5Blue extends LinearOpMode {
    private GoBildaPinpointDriver pinpoint;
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
    private RobotCords robot;
    private boolean redAlliance = false;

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
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedMotor = hardwareMap.get(DcMotor.class, "IM2");
        feedMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feedMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "OP");
        pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.pipelineSwitch(0);
        limelight.start();
        telemetry.update();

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

        robot.setObeliskPosition();

        if (opModeIsActive()) {
            // Use field coordinates in inches; the blue route starts at negative x.
            robot.setStartPose(-14.25, 8.75);

            robot.driveToPose(-20.8, 95.8, 47.5, false);
            robot.shootThreeBalls();

            robot.driveToPose(-27.75, 82.5, -90, true);
            robot.collectBalls();

            robot.driveToPose(-28.3, 104, 43, false);
            robot.shootThreeBalls();

            robot.driveToPose(-27.75, 58.5, -90, true);
            robot.collectBalls();

            robot.driveToPose(-28.3, 104, 43, false);
            robot.shootThreeBalls();

            robot.driveToPose(-27.75, 34.5, -90, true);
            robot.collectBalls();

            feedMotor.setPower(0);
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double heading = pose.getHeading(AngleUnit.DEGREES);
            double fieldX = -pose.getY(DistanceUnit.INCH);
            double fieldY = pose.getX(DistanceUnit.INCH);
            // Transfer the final pose to TeleOp through the shared FTCData preferences.
            SharedPreferences prefs =
                    hardwareMap.appContext.getSharedPreferences("FTCData", Context.MODE_PRIVATE);
            SharedPreferences.Editor editor = prefs.edit();
            editor.putFloat("X", (float) fieldX);
            editor.putFloat("Y", (float) fieldY);
            editor.putFloat("Heading", (float) heading);
            editor.apply();

            telemetry.addData("X", fieldX);
            telemetry.addData("Y", fieldY);
            telemetry.addData("Heading", heading);
            telemetry.addLine("Final pose saved for TeleOp");
            telemetry.update();
        }
    }
}
