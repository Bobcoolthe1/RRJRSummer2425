package org.firstinspires.ftc.teamcode;
import com.acmerobotics.roadrunner.Pose2d;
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

/*
READ ALL OF THIS:
-For this Auto make sure to find all the TODOs and edit eh numbers based on your robot.
-For Road Runner watch this video. https://www.youtube.com/watch?v=x4WbBeTiCPg&t=405s . It will
tell you everthing you need to do to get Road Runner working for your robot/
IMPORTANT: Make sure to find all the TODOs and complete or your robot will NOT work
(on the left of the screen on android studios where there are 3 dots press on that and the button labaled TODOs press that to make sure you have found everything)

Sincerly, Jr Krawiec
 */

@TeleOp(name = "TeleSummer2425", group = "2425-JR")
public class TeleSummer2425 extends LinearOpMode {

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
    double heading = 0;

    double x1 = 28;
    double y1 = 28;
    double x2 = -28;
    double y2 = -28;
    double xr = 0;
    double yr = 0;

    //Ballons
    boolean Centric = true;
    boolean powercurved = false;
    boolean box = false;
    boolean border = false;

    private void Cords(double targetX, double targetY, double AngleDegrees, boolean Action, int Actionnumber) {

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
            double headingkP = headingError / 1.25 ;

            // Rotation correction scaled by voltage
            // ↑ Increase voltageScale → stronger turning response
            // ↓ Decrease voltageScale → weaker turning response
            double rotationCorrection = headingkP * voltageScale;

            // Motor power distribution:
            // ↑ Increase powerScale → faster movement overall
            // ↓ Decrease powerScale → slower movement
            // ↑ Increase rotationCorrection → stronger turning effect
            // ↓ Decrease rotationCorrection → weaker turning effect
            double frontLeftPower  = (robotY + robotX) * powerScale + rotationCorrection;
            double frontRightPower = (robotY - robotX) * powerScale - rotationCorrection;
            double backLeftPower   = (robotY - robotX) * powerScale + rotationCorrection;
            double backRightPower  = (robotY + robotX) * powerScale - rotationCorrection;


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

        if (Action) {
            Actionnumber = Math.max(1, Math.min(Actionnumber, 6));
            if (Actionnumber == 1) {
                Intake();
            } else if (Actionnumber == 2) {
                Outtake();
            } else if (Actionnumber == 3) {
                findBlock();
            } else if (Actionnumber == 4) {
                Spin(45);
            } else if (Actionnumber == 5) {
                Spin(-45);
            }
        }
    }
    private double AngleNorm(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
    private void cordsCurved(double endX, double endY,double headingcurved, double curveHeight) {

        powercurved = true;

        double steps = 5;

        // Get current position
        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        double startX = -pose.position.y + AddX;
        double startY = pose.position.x + AddY;

        // Find midpoint between start and end
        double midX = (startX + endX) / 2.0;
        double midY = (startY + endY) / 2.0;

        // Compute perpendicular direction to the line (normalized)
        double dx = endX - startX;
        double dy = endY - startY;
        double length = Math.hypot(dx, dy);
        double nx = -dy / length;
        double ny = dx / length;

        // Control point lifted off the line by curveHeight
        double ctrlX = midX + nx * -curveHeight;
        double ctrlY = midY + ny * -curveHeight;

        heading = Math.toRadians(-degree());
        double headingError = Math.toDegrees(AngleNorm(headingcurved + heading));
        double NE = headingError / 5;

        // Follow curve in small steps using Bezier equation
        for (int i = 0; i <= steps; i++) {
            double t = i / steps;

            double headingcurved2 = 0;
            if(i == 1){
                headingcurved2 = -degree();
            }else{

            }

            // Quadratic Bezier curve formula
            double x = Math.pow(1 - t, 2) * startX + 2 * (1 - t) * t * ctrlX + Math.pow(t, 2) * endX;
            double y = Math.pow(1 - t, 2) * startY + 2 * (1 - t) * t * ctrlY + Math.pow(t, 2) * endY;

            // Move your robot to (x, y)
            Cords(x,y,headingcurved2,false,0);
        }
        powercurved = false;
    }
    public double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
    private double degree(){

        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        double RRheading = Math.toDegrees(pose.heading.log());

        double totalheading = RRheading + AddAngle;
        return -totalheading;
    }
    private void findBlock() {
        limelight.reloadPipeline();

        double tx = 0, ty = 0;

        while (opModeIsActive()) {
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid()) {
                    tx = result.getTx();
                    ty = result.getTy();
                    break;
                } else {
                    telemetry.addLine("No block detected. Searching...");
                    telemetry.update();
                }

                if (gamepad1.right_trigger > 0) break;
                sleep(50);
            }

        //TODO: that first number you see below set it to the negitive of how many inches of the ground the camera is.
        double distance = -6.8 / Math.tan(Math.toRadians(ty));

        double relY = distance * Math.cos(Math.toRadians(tx));
        double relX = distance * Math.sin(Math.toRadians(tx));

        double robotHeading = Math.toRadians(degree());
        double fieldX = relX * Math.cos(robotHeading) - relY * Math.sin(robotHeading);
        double fieldY = relX * Math.sin(robotHeading) + relY * Math.cos(robotHeading);

        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        //TODO: these are the X and Y offests of the camera
        double x = -pose.position.y + AddX + fieldX + 3.8;
        double y = pose.position.x  + AddY + fieldY - 9.0;

        /*
        while (opModeIsActive()) {
            telemetry.addData("X", x);
            telemetry.addData("Y", y);
            telemetry.addData("Tx", tx);
            telemetry.addData("Degrees", degree());
            telemetry.addData("Total", totalDegree);
            telemetry.update();

            if (gamepad1.right_trigger > 0) {
                sleep(50);
                Cords(x, y, 0, false, 0);
            }
        }
         */

        Cords(x, y, degree(), false, 0);
    }
    private void hardReset(double KnownX, double KnownY, double KnownAngle) {

        //this is an idea to get the robot is a known position then set the x and y to that known position
        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        AddX = KnownX + pose.position.y;
        AddY = KnownY - pose.position.x;

        AddAngle = -Math.toRadians(KnownAngle + degree());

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

        }
    }
    private double DNE() {

        //i did not do this at all (my goat copilot cooked)
        // Update robot pose estimate
        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();

        double RRX = -pose.position.y + AddX;
        double RRY = pose.position.x + AddY;

        double x = RRX;
        double y = RRY;
        double xMin = x2;
        double xMax = x1;
        double yMin = y2;
        double yMax = y1;

        // Distance to each edge
        double dxLeft = Math.abs(x - xMin);
        double dxRight = Math.abs(xMax - x);
        double dyBottom = Math.abs(y - yMin);
        double dyTop = Math.abs(yMax - y);

        // If inside the rectangle, return the smallest distance to any edge
        if (x >= xMin && x <= xMax && y >= yMin && y <= yMax) {
            return Math.min(Math.min(dxLeft, dxRight), Math.min(dyBottom, dyTop));
        }

        // If outside, compute distance to nearest edge or corner
        double dx = 0;
        if (x < xMin) dx = xMin - x;
        else if (x > xMax) dx = x - xMax;

        double dy = 0;
        if (y < yMin) dy = yMin - y;
        else if (y > yMax) dy = y - yMax;

        // If outside in both x and y, return distance to nearest corner
        if (dx > 0 && dy > 0) {
            return Math.hypot(dx, dy);
        }

        // If outside in only one direction, return that distance
        return Math.max(dx, dy);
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

        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // Servo
        camera = hardwareMap.get(Servo.class, "camera");
        camera.setPosition(0.88);

        //RoadRunner
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, Math.toRadians(0)));

        waitForStart();

        while (opModeIsActive()) {
            // Update robot pose estimate
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();

            //TODO: Be my guest and try and finish this i don't even remember what i was doing. (i went on vacation, loveeddd it, Rehoboth)
            //Also the DNE() function is part of this
            double scaleFactor = 1;
            if(border){
                drive.updatePoseEstimate();
                Pose2d pose2 = drive.localizer.getPose();
                double RRX = -pose2.position.y + AddX;
                double RRY = pose2.position.x + AddY;
                if (x1 < RRX){
                    xr = x1 - 1.5;

                } else if (x2 > RRX){
                    xr = x2 + 1.5;
                }else{
                    xr = 0;
                }

                if (y1 < RRY){
                    yr = y1 - 1.5;
                } else if (y2 > RRY){
                    yr = y2 + 1.5;
                }else{
                    yr = 0;
                }
                if(xr ==0 && yr == 0){
                    box = false;
                }else{
                    box = true;
                }
                if (box){
                    Cords(xr,yr,0,false,0);
                }


                double inputX = gamepad1.left_stick_x;
                double inputY = -gamepad1.left_stick_y;

                double centerX = (x1 + x2) / 2.0;
                double centerY = (y1 + y2) / 2.0;

                double toCenterX = centerX - RRX;
                double toCenterY = centerY - RRY;

                double inputMag = Math.sqrt(inputX * inputX + inputY * inputY);
                double centerMag = Math.sqrt(toCenterX * toCenterX + toCenterY * toCenterY);

                double normInputX = inputX / (inputMag + 1e-6);
                double normInputY = inputY / (inputMag + 1e-6);

                double normCenterX = toCenterX / (centerMag + 1e-6);
                double normCenterY = toCenterY / (centerMag + 1e-6);

                double alignment = normInputX * normCenterX + normInputY * normCenterY;

                scaleFactor = 1.0 - Math.max(0, -alignment);
            }

            double inputX = gamepad1.left_stick_x;
            double inputY = -gamepad1.left_stick_y;

            double xyScale = gamepad1.left_stick_button ? 2 : 1;
            double rxScale = gamepad1.right_stick_button ? 1 : 2;

            double x = inputX / xyScale * scaleFactor;
            double y = inputY / xyScale * scaleFactor;
            double rx = gamepad1.right_stick_x / rxScale;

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

            // Set motor powers
            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            //Actions
            //TODO: Switch out LEFT trigger with what ever button us want to use for even more actions
            if (gamepad1.dpad_up && gamepad1.left_trigger == 0){
                findBlock();
            }
            if (gamepad1.dpad_down && gamepad1.left_trigger == 0){
                cordsCurved(0,50,0,30);
            }
            if (gamepad1.dpad_left && gamepad1.left_trigger == 0){
                //Score
                Cords(-20.4,10.1,45, false,0);
            }
            if (gamepad1.dpad_right && gamepad1.left_trigger == 0){
                //Home
                Cords(0,0,0, false,0);
            }
            if (gamepad1.dpad_up && gamepad1.left_trigger > 0){
                Cords(0,0,0,false,0);
                timir(7);
                hardReset(0,0,0);
                Cords(-20.4,10.1,45, false,0);
            }
            if (gamepad1.dpad_down && gamepad1.left_trigger > 0){
            }
            if (gamepad1.dpad_left && gamepad1.left_trigger > 0){
                if(camera.getPosition() > 0 && camera.getPosition() < 1 ){
                    camera.setPosition( camera.getPosition() + 0.015);
                }
            }
            if (gamepad1.dpad_right && gamepad1.left_trigger > 0){
                if(camera.getPosition() > 0 && camera.getPosition() < 1 ){
                    camera.setPosition( camera.getPosition() - 0.015);
                }
            }


            telemetry.addData("X",-pose.position.y + AddX);
            telemetry.addData("Y",pose.position.x + AddY);
            telemetry.addData("Heading-Log",Math.toDegrees(-pose.heading.log()) + AddAngle);
            telemetry.update();

            if(isStopRequested()){
                limelight.close();
                sleep(50);
            }
        }
    }
}

