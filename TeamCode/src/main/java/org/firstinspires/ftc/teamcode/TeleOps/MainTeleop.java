package org.firstinspires.ftc.teamcode.TeleOps;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Utils.PIDFController;
import org.firstinspires.ftc.teamcode.systems.AprilTagCamera;
import org.firstinspires.ftc.teamcode.systems.Intake;
import org.firstinspires.ftc.teamcode.systems.Transfer;
import org.firstinspires.ftc.teamcode.systems.Shooter;

import org.firstinspires.ftc.teamcode.systems.Wheels;

@TeleOp(name = "MainTeleOpBlue", group = "Main ")
@Config
public class MainTeleop extends LinearOpMode {

    private float rotation;
    private double clusterX;

    private PIDFController rotationController;

    public static double rotKP = 0.0004;
    public static double rotKI = 0;
    public static double rotKD = 0.034;


    Wheels wheels;
    IMU imu;
    Transfer transfer;
    Shooter shooter;
    Intake intake;

    AprilTagCamera aprilTagCamera;
    private double transferPower = 0;


    int targetVelocity = 0;
    public static int TargetVelocity = 2500;

    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        imu = hardwareMap.get(IMU.class, "imu");
        intake = new Intake(this);
        transfer = new Transfer(this);
        shooter = new Shooter(this);
        wheels = new Wheels(this, imu);
//        aprilTagCamera = new AprilTagCamera(this);
//        aprilTagCamera.startDashboardStream(60);

        rotationController = new PIDFController(
                rotKP, rotKI, rotKD, 0
        );

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Speed", "Waiting to start");
        telemetry.update();

        runtime.reset();
        imu.resetYaw();

        boolean shootingOn = false;
        boolean lastpress = false;

        waitForStart();
        runtime.reset();
        shooter.setShotingPower(0);

        while (opModeIsActive()) {
            double startTime = runtime.milliseconds();
            double shooterVelocity = shooter.rigtShotingMotor.getVelocity() * 60/28;
            shooter.setHoodPosition(Shooter.UP);
            if (gamepad1.options) {
                imu.resetYaw();
            }

            wheels.setMaxSpeed(1 - (gamepad1.left_trigger * 0.8));

            // ================= FIXED TRANSFER + INTAKE LOGIC =================

            // Intake
            if (gamepad1.right_trigger > 0.2) {
                intake.activateIntake(1.0);
            }
            else if (gamepad1.square) {
                intake.activateIntake(-1);
                transferPower = -1;
            }
            else {
                intake.activateIntake(0);
                transferPower = 0;
            }

            // Shooter feeding (override intake)
            if (gamepad1.right_bumper && shooterVelocity >= (targetVelocity - 35)) {
                transferPower = 1;
            }

            // Manual override (highest priority)
            if (gamepad1.triangle) {
                transferPower = 1;
            }
            else if (gamepad1.cross) {
                transferPower = -1;
            }

            // Apply once
            transfer.setTransferPower(transferPower);

            // ================================================================

            if (gamepad1.left_bumper && !lastpress) {
                shootingOn = !shootingOn;
            }
            lastpress = gamepad1.left_bumper;

            if (shootingOn) {
                targetVelocity = TargetVelocity;
            } else {
                targetVelocity = 0;
            }

            if (targetVelocity == 0) {
                shooter.setShotingPower(0);
            } else {
                shooter.shooterPID(targetVelocity);
            }

            if (shooterVelocity >= (targetVelocity - 30) && targetVelocity !=0) {
                gamepad1.rumble(100);
            }

            double endTime = runtime.milliseconds();


            TelemetryPacket packet = new TelemetryPacket();
            packet.put("time", runtime.nanoseconds());
//            packet.put("shooting velocity", shooterVelocity);
            packet.put("loop time", endTime - startTime);

            FtcDashboard.getInstance().sendTelemetryPacket(packet);

            telemetry.addData("loop time", endTime - startTime);


            // Get AprilTag bearing
//            clusterX = aprilTagCamera.getClusterBearing();

            telemetry.addData("AprilTag Bearing", clusterX);
//            telemetry.addData(
//                    "AprilTags Detected",
//                    aprilTagCamera.getDetectionCount()
//            );

            if (gamepad1.options) {
                imu.resetYaw();
            }

            // Camera streaming controls

            // Update PID coefficients
            rotationController.kP = rotKP;
            rotationController.kI = rotKI;
            rotationController.kD = rotKD;

            // Auto aim / manual rotation
            if (gamepad1.left_trigger>0.2) {

                rotation = (float) rotationController.calculate(
                        0, clusterX
                );

                rotation = Math.max(-0.8f,
                          Math.min(0.8f, rotation));

            } else {

                rotation = gamepad1.right_stick_x;
                rotationController.reset();
            }
            shooter.setHoodPosition(Shooter.UP)     ;    // Drive
            wheels.setMaxSpeed(
                    1 - 0.7 * gamepad1.left_trigger
            );

            wheels.driveByJoystickFieldOriented(
                    gamepad1.left_stick_x,
                    -gamepad1.left_stick_y,
                    rotation
            );

        }

        // Release camera resources
//        aprilTagCamera.close();
            telemetry.update();

    }
}