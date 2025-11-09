package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "AutonomousV01 (Blocks to Java)")
public class EricAutonCode extends LinearOpMode {

    private DcMotor Launcher;
    private DcMotor CoreHex;
    private CRServo RealProdder;
    private CRServo Slapper;
    private CRServo UpperIntake;
    private DcMotor backLeft;
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backRight;
    double LaunchPower;
    ElapsedTime Timer;

    @Override
    public void runOpMode() {

        int ballsLaunched;

        Launcher = hardwareMap.get(DcMotor.class, "Launcher");
        CoreHex = hardwareMap.get(DcMotor.class, "CoreHex");
        RealProdder = hardwareMap.get(CRServo.class, "RealProdder");
        Slapper = hardwareMap.get(CRServo.class, "Slapper");
        UpperIntake = hardwareMap.get(CRServo.class, "UpperIntake");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        // Put initialization blocks here.
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();

        // How to change power
        LaunchPower = -0.475;
        Timer = new ElapsedTime();
        Launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (opModeIsActive()) {

            // Put run blocks here.
            Timer.reset();

            while (opModeIsActive()) {

                // Shooting
                while (Timer.milliseconds() < 20000 && opModeIsActive()) {
                    Launcher.setPower(LaunchPower);

                    if (-740 >= ((DcMotorEx) Launcher).getVelocity(AngleUnit.DEGREES) && -775 <= ((DcMotorEx) Launcher).getVelocity(AngleUnit.DEGREES) && Timer.milliseconds() > 2000) {
                        CoreHex.setPower(-0.4);
                    } else {
                        CoreHex.setPower(0);
                    }
                    if (Timer.milliseconds() > 11000) {
                        RealProdder.setPower(0.4);
                        Slapper.setPower(1);
                        UpperIntake.setPower(-1);
                    } else if (Timer.milliseconds() > 7000) {
                        CoreHex.setPower(-0.4);
                    } else if (Timer.milliseconds() > 5000) {
                        Launcher.setPower(LaunchPower);
                    } else if (Timer.milliseconds() > 4000) {
                        Launcher.setPower(LaunchPower);
                    }
                }

                CoreHex.setPower(0);
                Launcher.setPower(0);
                UpperIntake.setPower(0);
                RealProdder.setPower(0);
                Slapper.setPower(0);

                //Moving
                ElapsedTime timer = new ElapsedTime();
                while (opModeIsActive() && timer.seconds() < 3.5) {
                    backLeft.setPower(-1);
                    backRight.setPower(0);
                    frontLeft.setPower(0);
                    frontRight.setPower(-1);
                }
            }
        }
    }
}