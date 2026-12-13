package org.firstinspires.ftc.teamcode.TeleOps;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.systems.Intake;
import org.firstinspires.ftc.teamcode.systems.Transfer;
import org.firstinspires.ftc.teamcode.systems.Shooter;

import org.firstinspires.ftc.teamcode.systems.Wheels;

@TeleOp(name = "MainTeleOpBlue", group = "Main ")
@Config
public class MainTeleop extends LinearOpMode {

    Wheels wheels;
    IMU imu;
    Transfer transfer;
    Shooter shooter;
    Intake intake;


    private double transferPower = 0;


    int targetVelocity = 0;

    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        imu = hardwareMap.get(IMU.class, "imu");
        intake = new Intake(this);
        transfer = new Transfer(this);
        shooter = new Shooter(this);
        wheels = new Wheels(this, imu);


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
            double shooterVelocity = shooter.leftShotingMotor.getVelocity();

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
            if (gamepad1.right_bumper && shooterVelocity >= (targetVelocity - 35) && shooterVelocity <= (targetVelocity + 35)  ) {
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
                targetVelocity = 3000;
            } else {
                targetVelocity = 0;
            }

            if (targetVelocity == 0) {
                shooter.setShotingPower(0);
            } else {
                shooter.shooterPID(targetVelocity);
            }

            if (shooterVelocity >= (targetVelocity - 30) && shooterVelocity > 50) {
                gamepad1.rumble(100);
            }

            double endTime = runtime.milliseconds();

            wheels.driveByJoystickFieldOriented(
                    gamepad1.left_stick_x,
                    -gamepad1.left_stick_y,
                    gamepad1.right_stick_x
            );

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("time", runtime.nanoseconds());
            packet.put("shooting velocity", shooterVelocity);
            packet.put("loop time", endTime - startTime);

            FtcDashboard.getInstance().sendTelemetryPacket(packet);

            telemetry.addData("loop time", endTime - startTime);


            telemetry.update();
        }
    }
}