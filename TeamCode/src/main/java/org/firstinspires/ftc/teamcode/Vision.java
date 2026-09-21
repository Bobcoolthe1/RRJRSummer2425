package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Predicate;

/** Standalone AprilTag and colored-ball position experiment using a webcam and Limelight. */
@TeleOp(name = "Vision", group = "Senor")
public class Vision extends LinearOpMode {
    private static final double WEBCAM_HEADING_OFFSET_DEGREES = 12;
    private static final double IMAGE_WIDTH_PX = 320;
    private static final double IMAGE_HEIGHT_PX = 240;
    private static final double FIELD_OF_VIEW_DEGREES = 24;
    private static final double DEGREES_PER_PIXEL_X = (FIELD_OF_VIEW_DEGREES / IMAGE_WIDTH_PX);
    private static final double DEGREES_PER_PIXEL_Y = (FIELD_OF_VIEW_DEGREES / IMAGE_HEIGHT_PX);
    private static final double BALL_RADIUS_INCHES = 2.5;
    private static final double FOCAL_LENGTH_X_PX =
            IMAGE_WIDTH_PX / (2.0 * Math.tan(Math.toRadians(FIELD_OF_VIEW_DEGREES / 2.0)));
    private static final double FOCAL_LENGTH_Y_PX =
            IMAGE_HEIGHT_PX / (2.0 * Math.tan(Math.toRadians(FIELD_OF_VIEW_DEGREES / 2.0)));

    private AprilTagProcessor aprilTag;
    private double webcamDistance = 0;
    private Limelight3A limelight;
    private int tagId = 0;
    private double limelightDistance = 0;

    @Override
    public void runOpMode() {
        AprilTagLibrary.Builder libraryBuilder = new AprilTagLibrary.Builder();

        double customTagSize = 171.45;
        libraryBuilder.addTag(11, "Tag11", customTagSize, DistanceUnit.MM);
        libraryBuilder.addTag(21, "Tag21", customTagSize, DistanceUnit.MM);
        libraryBuilder.addTag(22, "Tag22", customTagSize, DistanceUnit.MM);
        libraryBuilder.addTag(23, "Tag23", customTagSize, DistanceUnit.MM);

        AprilTagLibrary customLibrary = libraryBuilder.build();

        aprilTag =
                new AprilTagProcessor.Builder()
                        .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                        .setTagLibrary(customLibrary)
                        .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                        .build();

        aprilTag.setDecimation(2);

        ColorBlobLocatorProcessor purpleBalls =
                new ColorBlobLocatorProcessor.Builder()
                        .setTargetColorRange(ColorRange.ARTIFACT_PURPLE)
                        .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                        .setBlurSize(5)
                        .setDilateSize(15)
                        .setErodeSize(15)
                        .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                        .build();

        ColorBlobLocatorProcessor greenBalls =
                new ColorBlobLocatorProcessor.Builder()
                        .setTargetColorRange(ColorRange.ARTIFACT_GREEN)
                        .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                        .setBlurSize(5)
                        .setDilateSize(15)
                        .setErodeSize(15)
                        .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                        .build();

        // Use the camera's default exposure settings for this experiment.
        VisionPortal portal =
                new VisionPortal.Builder()
                        .addProcessor(greenBalls)
                        .addProcessor(purpleBalls)
                        .addProcessor(aprilTag)
                        .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                        .build();

        List<ColorBlobLocatorProcessor.Blob> lastPurpleBlobs = new ArrayList<>();
        List<ColorBlobLocatorProcessor.Blob> lastGreenBlobs = new ArrayList<>();

        telemetry.setMsTransmissionInterval(100);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Ready to detect AprilTags");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            List<AprilTagDetection> detections = aprilTag.getDetections();
            webcamDistance = 0;
            if (!detections.isEmpty()) {
                for (AprilTagDetection detection : detections) {
                    if (detection.ftcPose != null) {
                        webcamDistance = detection.ftcPose.range;
                        telemetry.addData("Tag ID - Web", detection.id);
                        telemetry.addData("Distance - Web", "%.1f", webcamDistance);
                    } else {
                        telemetry.addLine("No tags detected - Web");
                    }
                }
            } else {
                telemetry.addLine("No tags detected - Web");
            }

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                if (result.getFiducialResults() != null && !result.getFiducialResults().isEmpty()) {
                    LLResultTypes.FiducialResult fiducial = result.getFiducialResults().get(0);
                    tagId = fiducial.getFiducialId();
                    Pose3D robotPose = fiducial.getRobotPoseTargetSpace();

                    if (robotPose != null) {
                        double targetDepthInches = Math.abs(robotPose.getPosition().z) * 39.3701;
                        limelightDistance =
                                targetDepthInches * Math.cos(Math.toRadians(result.getTyNC()));

                        telemetry.addData("Tag ID - LL", tagId);
                        telemetry.addData("Distance - LL", "%.1f", limelightDistance);

                        if (webcamDistance > 0 && limelightDistance > 0) {
                            telemetry.addData(
                                    "Distance - Avg",
                                    "%.1f",
                                    (webcamDistance + limelightDistance) / 2);
                        } else {
                            telemetry.addData("Distance - Avg", "Null");
                        }
                    }
                }
            } else {
                telemetry.addLine("No tags detected - LL");
            }
            telemetry.addLine();

            // Refresh detections on trigger input; keep displaying the last captured blobs.
            if (gamepad1.right_trigger > 0 || gamepad2.right_trigger > 0) {
                List<ColorBlobLocatorProcessor.Blob> purpleBlobs = purpleBalls.getBlobs();
                List<ColorBlobLocatorProcessor.Blob> greenBlobs = greenBalls.getBlobs();

                // Reject contours outside the configured shape and size thresholds.
                Predicate<ColorBlobLocatorProcessor.Blob> blobFilter =
                        blob -> {
                            Circle c = blob.getCircle();
                            double r = c.getRadius();
                            return blob.getCircularity() < 0.6
                                    || blob.getContourArea() < 50
                                    || blob.getContourArea() > 20000
                                    || r < 15
                                    || r > 75;
                        };

                purpleBlobs.removeIf(blobFilter);
                greenBlobs.removeIf(blobFilter);

                lastPurpleBlobs = purpleBlobs;
                lastGreenBlobs = greenBlobs;
            }
            reportBallPositions("Purple Ball", lastPurpleBlobs);
            reportBallPositions("Green Ball", lastGreenBlobs);

            telemetry.update();
            idle();
        }
        portal.close();
    }

    /** Reports approximate ball positions from apparent radius and camera geometry. */
    private void reportBallPositions(String label, List<ColorBlobLocatorProcessor.Blob> blobs) {
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            Circle circle = blob.getCircle();
            double horizontalAngle =
                    ((circle.getX() - IMAGE_WIDTH_PX / 2.0) * DEGREES_PER_PIXEL_X)
                            - WEBCAM_HEADING_OFFSET_DEGREES;
            double verticalAngle = ((circle.getY() - IMAGE_HEIGHT_PX / 2.0) * DEGREES_PER_PIXEL_Y);
            double distanceX = (BALL_RADIUS_INCHES * FOCAL_LENGTH_X_PX) / circle.getRadius();
            double distanceY = (BALL_RADIUS_INCHES * FOCAL_LENGTH_Y_PX) / circle.getRadius();
            double x =
                    distanceX
                            * Math.sin(Math.toRadians(horizontalAngle))
                            / Math.cos(Math.toRadians(verticalAngle));
            double y =
                    distanceY
                            * Math.cos(Math.toRadians(horizontalAngle))
                            / Math.cos(Math.toRadians(verticalAngle));
            double distance = Math.sqrt(x * x + y * y);
            telemetry.addData(
                    label, "%d %.1f (%.1f,%.1f)", (int) circle.getRadius(), distance, x, y);
        }
    }
}
