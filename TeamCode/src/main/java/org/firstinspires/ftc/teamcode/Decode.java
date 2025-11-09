package org.firstinspires.ftc.teamcode;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

@Autonomous(name = "Decode", group = "JR")
public class Decode extends LinearOpMode {

    //Declarations
    private DcMotor backRight = null;
    private DcMotor backLeft = null;
    private DcMotor frontRight = null;
    private DcMotor frontLeft = null;
    private DcMotor outtakeL = null;
    private DcMotor outtakeR = null;
    private DcMotor sorter = null;
    private DcMotor intakeM = null;
    private MecanumDrive drive;
    private Limelight3A limelight;
    private Servo linearServo = null;
    private IMU imu = null;
    private VoltageSensor voltageSensor = null;

    //Numbers
    double AddAngle = 0;
    double AddX = 0;
    double AddY = 0;
    double heading = 0;
    double TagNumber = 0;

    //Ballons
    boolean Centric = false;
    boolean powercurved = false;
    boolean Otherside = false;
    boolean Red = false;
    boolean Betterbot = true;
    boolean Tele = false;

    double osy = 0;
    double osx = -12;
    double XFlip = 1;
    double DegreeFlip = 1;
    double Minus67 = -0.02;


    private void Cords(double targetX, double targetY, double AngleDegrees) {


        //Games specific stuff(Decode)


        targetX = (targetX + osx) * XFlip;
        targetY = targetY + osy;
        AngleDegrees = AngleDegrees * DegreeFlip;

        final long startTime = System.currentTimeMillis();
        final double angleTolerance = Math.toRadians(1);       // within ±1° heading
        final double positionTolerance = 1;                    // within 1 Inch of target
        final double targetHeading = Math.toRadians(AngleDegrees);


        while (opModeIsActive() && System.currentTimeMillis() - startTime < 7500) {




            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();




            //Don't question it.
            double currentX = -pose.position.y + AddX;
            double currentY = pose.position.x + AddY;




            double deltaX = targetX - currentX;
            double deltaY = targetY - currentY;
            double distance = Math.hypot(deltaX, deltaY);




            heading = Math.toRadians(-degree());
            double headingError = AngleNorm(targetHeading + heading);




            if (Math.abs(distance) < positionTolerance && Math.abs(headingError) < angleTolerance) {
                stopMotors();
                return;
            }




            if (gamepad1.right_trigger > 0) {
                stopMotors();
                return;
            }




            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);




            double robotX = deltaX * cosHeading + deltaY * sinHeading;
            double robotY = -deltaX * sinHeading + deltaY * cosHeading;




            // TODO: Tweak these numbers until they work with your bot.
            // Distance scaling:
            // ↑ Increase → slower ramp-up in power at longer distances
            // ↓ Decrease → power ramps up faster even at short distances
            double distanceScale = Math.min(1.0, distance / 20.001);




            // Nonlinear curve: exponent controls steepness of drop-off
            // ↑ Increase → more aggressive drop-off at short range (less power when close)
            // ↓ Decrease → smoother scaling, more power even when close
            distanceScale = Math.pow(distanceScale, 3);




            //DON'T CHANGE
            double voltageScale = voltageSensor.getVoltage() / 14.0;




            // Power floor: minimum power output
            // ↑ Increase → robot always moves with more force (less fine control)
            // ↓ Decrease → allows lower power, but risks stalling at low voltage/distance
            double powerScale = Math.max(0.3, voltageScale * distanceScale);




            // Curved power mode: (Prob dont change this)
            // ↑ Increase → stronger boost (can overpower motors if not clamped)
            // ↓ Decrease → gentler boost, more control
            if (powercurved) {
                powerScale = powerScale * 1.5;
                clamp(powerScale, 0, 1); // Clamp keeps power within safe range
            }




            // Heading correction gain:
            // ↑ Increase → weaker rotation correction (slower turning)
            // ↓ Decrease → stronger correction (faster turning, risk of overshoot)
            double headingkP = headingError / 1.25;




            // Rotation correction scaled by voltage
            // ↑ Increase voltageScale → stronger turning response
            // ↓ Decrease voltageScale → weaker turning response
            double rotationCorrection = headingkP * voltageScale;




            // Motor power distribution:
            // ↑ Increase powerScale → faster movement overall
            // ↓ Decrease powerScale → slower movement
            // ↑ Increase rotationCorrection → stronger turning effect
            // ↓ Decrease rotationCorrection → weaker turning effect
            double frontLeftPower = (robotY + robotX) * powerScale + rotationCorrection;
            double frontRightPower = (robotY - robotX) * powerScale - rotationCorrection;
            double backLeftPower = (robotY - robotX) * powerScale + rotationCorrection;
            double backRightPower = (robotY + robotX) * powerScale - rotationCorrection;




            double frontLeftPower2 = robotY + robotX + rotationCorrection;
            double frontRightPower2 = robotY - robotX - rotationCorrection;
            double backLeftPower2 = robotY - robotX + rotationCorrection;
            double backRightPower2 = robotY + robotX - rotationCorrection;




            double maxPower = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower2), Math.abs(frontRightPower2)),
                    Math.max(Math.abs(backLeftPower2), Math.abs(backRightPower2))
            ));




            frontLeft.setPower(frontLeftPower / maxPower);
            frontRight.setPower(frontRightPower / maxPower);
            backLeft.setPower(backLeftPower / maxPower);
            backRight.setPower(backRightPower / maxPower);




            telemetry.addData("Dis", distance);
            telemetry.addData("TargetY", targetY);
            telemetry.addData("Heading-Error", -Math.toDegrees(headingError));
            telemetry.addData("RotationCorrection", rotationCorrection);
            telemetry.addData("powerScale", powerScale);
            telemetry.update();




            idle();
        }
        stopMotors();
    }
    private double AngleNorm(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
    private void Spin(double Degree){


    }
    public double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    private void stopMotors() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
    }
    private double degree() {




        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        double RRheading = Math.toDegrees(pose.heading.log());




        double totalheading = RRheading + AddAngle;
        return -totalheading;
    }
    private void timir(double time) {
        ElapsedTime timer3 = new ElapsedTime();
        while (opModeIsActive() && timer3.seconds() < time) {




        }
    }
    
    private void Sorter(int Slot1, int Slot2, int Slot3) {
        outtakeL.setPower(1);
        outtakeL.setPower(-1);


        // Store all ball inputs in an array for easy looping
        int[] ballInputs = {Slot1, Slot2, Slot3};


        // Define target positions for each ball number (1-based index)
        int[] ballPositions = {0, 300, 420, 540}; // Position 0 is unused
        int leeway = 2;


        // Loop through each ball input
        for (int i = 0; i < ballInputs.length; i++) {
            int currentBall = ballInputs[i]; // Get current ball number


            // Check if ball number is valid and servo is in ready position
            while (opModeIsActive()) {
                if (currentBall >= 1 && currentBall <= 3 && linearServo.getPosition() < 30 && outtakeR.getPower() > 0.95 && outtakeL.getPower() > 0.95) {
                    int targetPos = ballPositions[currentBall];
                    sorter.setTargetPosition(targetPos);


                    int currentPos = sorter.getCurrentPosition();


                    if (Math.abs(currentPos - targetPos) <= leeway) {
                        linearServo.setPosition(100);
                        timir(1);
                        linearServo.setPosition(0);
                    }
                    break;
                }
            }
        }


        // Stop outtake motor
        outtakeL.setPower(0);
        outtakeR.setPower(0);
    }
    private void Intake(int Slot1, int Slot2, int Slot3) {

        // Update robot pose estimate
        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();

        intakeM.setPower(1);

        // Store all ball inputs in an array for easy looping
        int[] ballInputs = {Slot1, Slot2, Slot3};

        // Define target positions for each ball number (1-based index)
        int[] ballPositions = {0, 120, 240, 360}; // Position 0 is unused
        int leeway = 2;

        // Loop through each ball input
        for (int i = 0; i < ballInputs.length; i++) {
            int currentBall = ballInputs[i]; // Get current ball number


            // Check if ball number is valid
            if (currentBall >= 1 && currentBall <= 3 && intakeM.getPower() > 0.8) {
                int targetPos = ballPositions[currentBall];
                int currentPos = sorter.getCurrentPosition();


                if (Math.abs(currentPos - targetPos) <= leeway) {
                    sorter.setTargetPosition(targetPos);
                    double currentX = -pose.position.y + AddX;
                    double currentY = pose.position.x + AddY;
                    double movement = -2;
                    Cords(currentX + movement, currentY, -90);
                }
            }
        }
        intakeM.setPower(0);
    }
    private void Outake2(int NumberofTimes,double Speed){
        outtakeR.setPower(1);
        outtakeL.setPower(-1);
        for (int i = 0; i < NumberofTimes; i++) {
            while (opModeIsActive()) {
                if (outtakeL.getPower() > Speed + Minus67 && outtakeR.getPower() > Speed + Minus67) {
                    linearServo.setPosition(1);
                    break;
                }
            }
            timir(0.25);
            linearServo.setPosition(0);
        }
        outtakeL.setPower(0);
        outtakeR.setPower(0);
    }
    private void Intake2(int NumberofTimes){
        // Update robot pose estimate
        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();

        intakeM.setPower(1);

        for (int i = 0; i < NumberofTimes; i++) {
            double movement = -2;
            double currentX = -pose.position.y + AddX;
            double currentY = pose.position.x + AddY;
            Cords(currentX + movement, currentY, -90);
            timir(0.75);
        }

        intakeM.setPower(0);
    }

    @Override
    public void runOpMode() {
        // Initialize drive motors
        backLeft = hardwareMap.get(DcMotor.class, "BL");
        backRight = hardwareMap.get(DcMotor.class, "BR");
        frontLeft = hardwareMap.get(DcMotor.class, "FL");
        frontRight = hardwareMap.get(DcMotor.class, "FR");

        outtakeL = hardwareMap.get(DcMotor.class, "OL");
        outtakeR = hardwareMap.get(DcMotor.class, "OR");
        sorter = hardwareMap.get(DcMotor.class, "SO");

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

        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //Servos
        linearServo = hardwareMap.get(Servo.class, "LS");

        //RoadRunner
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, Math.toRadians(0)));

        waitForStart();

        if (opModeIsActive()) {

            if (Otherside) {
                osy = 144;
                osx = -24;
            }
            if (Red) {
                XFlip = -1;
                DegreeFlip = -1;
            }

            if (Betterbot) {
                while (opModeIsActive()) {
                    LLResult result = limelight.getLatestResult();
                    if (result != null && result.isValid()) {
                        TagNumber = limelight.getLatestResult().getBotposeTagCount();
                        if (TagNumber == 21 || TagNumber == 22 || TagNumber == 23) {
                            break;
                        }
                    } else {
                        telemetry.addLine("No block detected. Searching...");
                        telemetry.update();
                    }
                }
                //when we start alwasy have G in slot 1, P in slot 2 and 3)
                //21 = GPP
                //22 = PGP
                //23 = PPG
                if (TagNumber == 21) {
                    Spin(-26.6);
                    Sorter(1, 2, 3);
                    Cords(-28, 24, -90);
                    Intake(1, 2, 3);
                    Cords(-6, 6, -26.6);
                    Sorter(1, 2, 3);
                    Cords(-60, 6, -90);
                    timir(2);
                    Cords(-6, 6, -26.6);
                    Sorter(1, 2, 3);
                }
                if (TagNumber == 22) {
                    Spin(-26.6);
                    Sorter(2, 1, 3);
                    Cords(-28, 24, -90);
                    Intake(1, 2, 3);
                    Cords(-6, 6, -26.6);
                    Sorter(2, 1, 3);
                    Cords(-60, 6, -90);
                    timir(2);
                    Cords(-6, 6, -26.6);
                    Sorter(2, 1, 3);
                }
                if (TagNumber == 23) {
                    Spin(-26.6);
                    Sorter(2, 3, 1);
                    Cords(-28, 24, -90);
                    Intake(1, 2, 3);
                    Cords(-6, 6, -26.6);
                    Sorter(2, 3, 1);
                    Cords(-60, 6, -90);
                    timir(2);
                    Cords(-6, 6, -26.6);
                    Sorter(2, 3, 1);
                }
            } else {
                while (opModeIsActive()) {
                    LLResult result = limelight.getLatestResult();
                    if (result != null && result.isValid()) {
                        TagNumber = limelight.getLatestResult().getBotposeTagCount();
                        if (TagNumber == 21 || TagNumber == 22 || TagNumber == 23) {
                            break;
                        }
                    } else {
                        telemetry.addLine("No block detected. Searching...");
                        telemetry.update();
                    }
                }

                Spin(-65);
                Outake2(3,0.46);

                if (TagNumber == 21) {
                }
                if (TagNumber == 22) {
                }
                if (TagNumber == 23) {
                }
            }

            if (Tele) {
                // Update robot pose estimate
                drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();

                double inputX = -gamepad1.left_stick_x;
                double inputY = -gamepad1.left_stick_y;
                double xyScale = gamepad1.left_stick_button ? 2 : 1;
                double rxScale = gamepad1.right_stick_button ? 1 : 2;

                double x = inputX / xyScale;
                double y = inputY / xyScale;
                double rx = gamepad1.right_stick_x / rxScale;

                // Mode switch: flip between field-centric and robot-9centric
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

                // Set motor powers
                frontLeft.setPower(frontLeftPower);
                backLeft.setPower(backLeftPower);
                frontRight.setPower(frontRightPower);
                backRight.setPower(backRightPower);

                //Actions
                //TODO: Switch out LEFT trigger with what ever button us want to use for even more actions
                if (gamepad1.dpad_up && gamepad1.left_trigger == 0) {
                }
                if (gamepad1.dpad_down && gamepad1.left_trigger == 0) {
                }
                if (gamepad1.dpad_left && gamepad1.left_trigger == 0) {
                    //Score
                    Cords(-20.4, 10.1, 45);
                }
                if (gamepad1.dpad_right && gamepad1.left_trigger == 0) {
                    //Home
                    Cords(0, 0, 0);
                }
                if (gamepad1.dpad_up && gamepad1.left_trigger > 0) {
                }
                if (gamepad1.dpad_down && gamepad1.left_trigger > 0) {
                }

                telemetry.addData("X", -pose.position.y + AddX);
                telemetry.addData("Y", pose.position.x + AddY);
                telemetry.addData("Heading-Log", Math.toDegrees(-pose.heading.log()) + AddAngle);
                telemetry.update();

            }
        }
    }
}

