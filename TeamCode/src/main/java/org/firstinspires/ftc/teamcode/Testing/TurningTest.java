
package org.firstinspires.ftc.teamcode.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.Utils.PIDFController;
import org.firstinspires.ftc.teamcode.systems.AprilTagCamera;
import org.firstinspires.ftc.teamcode.systems.Wheels;

@TeleOp(name = "test: Turning", group = "Concept")
@Config
public class TurningTest extends LinearOpMode {

    private AprilTagCamera aprilTagCamera;

    IMU imu;
    private Wheels wheels;

    private float rotation;
    private double clusterX;

    private PIDFController rotationController;

    public static double rotKP = 0.0004;
    public static double rotKI = 0;
    public static double rotKD = 0.034;

    @Override
    public void runOpMode() {

        rotationController = new PIDFController(
                rotKP, rotKI, rotKD, 0
        );

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        // Initialize drivetrain
        imu = hardwareMap.get(IMU.class, "imu");
        wheels = new Wheels(this, imu);

        // Initialize AprilTag camera
        aprilTagCamera = new AprilTagCamera(this);

        // Start camera stream
        aprilTagCamera.startDashboardStream(60);

        waitForStart();

        while (opModeIsActive()) {

            // Get AprilTag bearing
            clusterX = aprilTagCamera.getClusterBearing();

            telemetry.addData("AprilTag Bearing", clusterX);
            telemetry.addData(
                    "AprilTags Detected",
                    aprilTagCamera.getDetectionCount()
            );

            if (gamepad1.options) {
                imu.resetYaw();
            }

            // Camera streaming controls

            // Update PID coefficients
            rotationController.kP = rotKP;
            rotationController.kI = rotKI;
            rotationController.kD = rotKD;

            // Auto aim / manual rotation
            if (gamepad1.right_bumper) {

                rotation = (float) rotationController.calculate(
                        0, clusterX
                );

                rotation = Math.max(-0.8f,
                        Math.min(0.8f, rotation));

            } else {

                rotation = gamepad1.right_stick_x;
                rotationController.reset();
            }

            // Drive
            wheels.setMaxSpeed(
                    1 - 0.7 * gamepad1.left_trigger
            );

            wheels.driveByJoystickFieldOriented(
                    gamepad1.left_stick_x,
                    -gamepad1.left_stick_y,
                    rotation
            );

            telemetry.update();
        }

        // Release camera resources
        aprilTagCamera.close();
    }
}
