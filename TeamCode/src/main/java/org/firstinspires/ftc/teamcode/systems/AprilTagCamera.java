package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraCompatibilityManager;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Handles AprilTag camera setup, detection, streaming, and cleanup.
 *
 * This class is intended to be owned by an OpMode. Create it after the
 * OpMode's hardwareMap is available, then call close() when finished.
 */
public class AprilTagCamera {

    private static final boolean USE_WEBCAM = true;

    // Camera VID/PID for the optional USB compatibility quirk.
    private static final int VENDOR_ID = 0x046d;
    private static final int PRODUCT_ID = 0x0892;

    private final LinearOpMode opMode;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public AprilTagCamera(LinearOpMode opMode) {
        this.opMode = opMode;
        initialize();
    }

    /**
     * Initializes the camera processor and VisionPortal.
     */
    private void initialize() {
        CameraCompatibilityManager.getInstance().addQuirk(
                VENDOR_ID,
                PRODUCT_ID,
                CameraCompatibilityManager.Quirk.AVOID_LIB_USB_RESET_DEVICE
        );

        aprilTag = new AprilTagProcessor.Builder().build();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(
                    opMode.hardwareMap.get(WebcamName.class, "Webcam 1")
            );
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    /**
     * Returns the bearing of the first detected AprilTag cluster.
     *
     * Preserves the original TurningTest behavior: single-tag detections
     * are not used as the aiming target. Returns 0 when no cluster is found.
     */
    public double getClusterBearing() {
        if (aprilTag == null) {
            return 0;
        }

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();

        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagClusterDetection) {
                return detection.ftcPose.bearing;
            }
        }

        return 0;
    }

    /**
     * Returns the number of AprilTag detections in the current frame.
     */
    public int getDetectionCount() {
        if (aprilTag == null) {
            return 0;
        }

        return aprilTag.getDetections().size();
    }

    /**
     * Starts sending the camera stream to FTC Dashboard.
     */
    public void startDashboardStream(int fps) {
        if (visionPortal != null) {
            FtcDashboard.getInstance().startCameraStream(visionPortal, fps);
        }
    }

    /**
     * Stops sending the camera stream to FTC Dashboard.
     */
    public void stopDashboardStream() {
        FtcDashboard.getInstance().stopCameraStream();
    }

    /**
     * Stops camera streaming through VisionPortal.
     */
    public void stopStreaming() {
        if (visionPortal != null) {
            visionPortal.stopStreaming();
        }
    }

    /**
     * Resumes camera streaming through VisionPortal.
     */
    public void resumeStreaming() {
        if (visionPortal != null) {
            visionPortal.resumeStreaming();
        }
    }

    /**
     * Releases the camera and stops the Dashboard stream.
     */
    public void close() {
        stopDashboardStream();

        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }

        aprilTag = null;
    }
}
