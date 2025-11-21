package org.firstinspires.ftc.teamcode;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//greefed
@Autonomous(name = "DecodeV2BLUE", group = "JR")
public class DecodeV2BLUE extends LinearOpMode {
    private MecanumDrive drive;
    private DcMotor backRight = null;
    private DcMotor backLeft = null;
    private DcMotor frontRight = null;
    private DcMotor frontLeft = null;
    private DcMotor OL = null;
    private DcMotor OR = null;
    private DcMotor IM1 = null;
    private DcMotor IM2 = null;
    private Servo OS = null;
    private IMU imu = null;
    private VoltageSensor voltageSensor = null;
    private double Flip = 1;
    private void stopMotors() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
    }
    private double degree() {
        double totalheading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        return -totalheading;
    }
    private void timir(double time) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < time) {
            telemetry.addData("Timer", "-Jr");
            idle();
        }
    }
    private void Outake (){
        double VS = -0.0393701 * (voltageSensor.getVoltage()) + 0.997244;
        OR.setPower(-VS);
        OL.setPower(VS);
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
    private void Intake(){
        IM1.setPower(0.6);
        IM2.setPower(0.6);
        while(opModeIsActive()){
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double currentX = -pose.position.y;
            double voltageScale = voltageSensor.getVoltage() / 14.0;
            double Power = 0.15 / voltageScale;
            frontLeft.setPower(Power);
            frontRight.setPower(Power);
            backLeft.setPower(Power);
            backRight.setPower(Power);
            if (currentX < -45) {
                break;
            }
        }
        stopMotors();
        IM1.setPower(-0.1);
        IM2.setPower(0);
    }
    private void Spin(double AngleDegrees) {
        AngleDegrees = AngleDegrees;
        double tolerance = 1;
        while (opModeIsActive()) {
            double heading = degree();
            double error = AngleDegrees - heading;
            if (Math.abs(error) < tolerance) break;
            double voltageScale = voltageSensor.getVoltage() / 14.0;
            double numberPower = (Math.abs(error) < 15) ? 0.25 : 0.45;
            double power = (error < 0) ? -numberPower / voltageScale : numberPower / voltageScale;
            frontLeft.setPower(power);
            backLeft.setPower(power);
            frontRight.setPower(-power);
            backRight.setPower(-power);
            telemetry.addData("Error", error);
            telemetry.addData("powerScale", numberPower);
            telemetry.addData("Degree", heading);
            telemetry.update();
            idle();
        }
        stopMotors();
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
        RobotCords Start = new RobotCords(
                this,
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                voltageSensor,
                imu,
                drive,
                Flip
        );
        waitForStart();
        if (opModeIsActive()) {
            IM1.setPower(-0.1);
            Start.DecodeCords(-0.4,67,  45);
            Outake();
            Start.DecodeCords(-15,74.4,-90);
            Intake();
            Start.DecodeCords(0,69,45);
            Outake();
            while(opModeIsActive()) {
                drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();
                double currentX = -pose.position.y;
                double currentY = pose.position.x;
                telemetry.addData("X", currentX);
                telemetry.addData("Y", currentY);
                telemetry.addData("Angle", degree());
                telemetry.addData("All of this Data is not really accurate","-JR");
                telemetry.update();
                if(gamepad1.right_trigger > 0 || gamepad2.right_trigger > 0){
                    break;
                }
            }
        }
    }
}