package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.acmerobotics.roadrunner.Pose2d;
public class RobotCords {
    private final LinearOpMode opmode;
    private final DcMotor frontLeft, frontRight, backLeft, backRight;
    private final VoltageSensor voltageSensor;
    private final IMU imu;
    private final MecanumDrive drive;
    private final double Flip;
    public RobotCords(LinearOpMode opmode,
                      DcMotor frontLeft,
                      DcMotor frontRight,
                      DcMotor backLeft,
                      DcMotor backRight,
                      VoltageSensor voltageSensor,
                      IMU imu,
                      MecanumDrive drive,
                      double Flip) {
        this.opmode = opmode;
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
        this.voltageSensor = voltageSensor;
        this.imu = imu;
        this.drive = drive;
        this.Flip = Flip;
    }
    private void stopMotors() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
    private double degree() {
        double totalHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        return -totalHeading;
    }
    public void DecodeCords(double targetX, double targetY, double AngleDegrees) {
        targetX = targetX * Flip;
        AngleDegrees = AngleDegrees * Flip;
        final double positionTolerance = 0.75;
        final double angleTolerance = 0.5;
        final double turnStartTolerance = 5;
        while (opmode.opModeIsActive()) {
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double heading = Math.toRadians(-degree());
            double currentX = -pose.position.y;
            double currentY = pose.position.x;
            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);
            if (Math.abs(distance) < positionTolerance) {
                stopMotors();
                break;
            }
            if (opmode.gamepad1.right_trigger > 0 || opmode.gamepad2.right_trigger > 0) {
                stopMotors();
                break;
            }
            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);
            double robotX = deltaX * cosHeading + deltaY * sinHeading;
            double robotY = -deltaX * sinHeading + deltaY * cosHeading;
            double distanceScale = Math.min(1.0, distance / 40);
            distanceScale = Math.pow(distanceScale, 4);
            double voltageScale = voltageSensor.getVoltage() / 14.0;
            double powerScale = Math.max(0.1, voltageScale * distanceScale);
            double frontLeftPower = (robotY + robotX) * powerScale;
            double frontRightPower = (robotY - robotX) * powerScale;
            double backLeftPower = (robotY - robotX) * powerScale;
            double backRightPower = (robotY + robotX) * powerScale;
            double maxPower = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
            ));
            frontLeft.setPower(frontLeftPower / maxPower * 0.8);
            frontRight.setPower(frontRightPower / maxPower * 0.8);
            backLeft.setPower(backLeftPower / maxPower * 0.8);
            backRight.setPower(backRightPower / maxPower * 0.8);
            opmode.telemetry.addData("Distance", distance);
            opmode.telemetry.addData("PowerScale", powerScale);
            opmode.telemetry.addData("Target", "(%.1f, %.1f)", targetX, targetY);
            opmode.telemetry.addData("Current", "(%.1f, %.1f)", currentX, currentY);
            opmode.telemetry.addData("Heading (deg)", Math.toDegrees(heading));
            opmode.telemetry.update();
            opmode.idle();
        }
        stopMotors();
        if (Math.abs(AngleDegrees - degree()) > turnStartTolerance) {
            while (opmode.opModeIsActive()) {
                double heading = degree();
                double error = AngleDegrees - heading;
                if (Math.abs(error) < angleTolerance) break;
                double voltageScale = voltageSensor.getVoltage() / 14.0;
                double numberPower = (Math.abs(error) < 15) ? 0.2 : 0.4;
                if(Math.abs(error) < 5){
                    numberPower = 0.1;
                }
                double power = (error < 0) ? -numberPower / voltageScale : numberPower / voltageScale;
                frontLeft.setPower(power);
                backLeft.setPower(power);
                frontRight.setPower(-power);
                backRight.setPower(-power);
                opmode.telemetry.addData("Turn Error", error);
                opmode.telemetry.addData("Power", numberPower);
                opmode.telemetry.addData("Heading", heading);
                opmode.telemetry.update();
                opmode.idle();
            }
            stopMotors();
        }
    }
}