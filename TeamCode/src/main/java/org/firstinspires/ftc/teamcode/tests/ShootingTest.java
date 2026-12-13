package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "Test Shooting", group = "Test")
public class ShootingTest extends LinearOpMode {
    public static double shootingMultiplier = 1.0;
    public static boolean manualForce = false;
    public static double force = 0.0;

    public static double aimingMultiplier = 1.0;
    public static boolean manualAim = false;
    public static double aimingFraction = 0;

    // Range is : 0.64 - closed, 0.57 - open
    final double closed = 0.64;
    final double open = 0.57;

    @Override
    public void runOpMode() throws InterruptedException {
        // Before loop
        Servo aimingServo = hardwareMap.get(Servo.class, "aiming");
        double newPosition;

        DcMotor shootingMotor = hardwareMap.get(DcMotor.class, "leftShootingMotor");
        shootingMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shootingMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        int flipDirection = 1;

        waitForStart();
        while (opModeIsActive()) { // OpMode is running
            if (Math.abs(gamepad1.right_stick_y) > 0.2) {
                newPosition = aimingServo.getPosition() + 0.0004 * gamepad1.right_stick_y * aimingMultiplier;
                if (newPosition > closed) {
                    aimingServo.setPosition(closed);
                } else if (newPosition < open) {
                    aimingServo.setPosition(open);
                } else {
                    aimingServo.setPosition(aimingServo.getPosition() + 0.02 * gamepad1.right_stick_y * aimingMultiplier);
                }
            }

            if (gamepad1.left_bumper) flipDirection = -1;

            if (manualForce) {
                shootingMotor.setPower(force);
            } else if (gamepad1.right_trigger > 0.2) {
                shootingMotor.setPower(gamepad1.right_trigger*flipDirection*shootingMultiplier);
            } else {
                shootingMotor.setPower(0);
            }

            flipDirection = 1;

            if (manualAim) {
                newPosition = closed - aimingFraction*(closed - open);
                aimingServo.setPosition(newPosition);
            }

            telemetry.addData("Servo position: ", aimingServo.getPosition());
            telemetry.update();
        }
    }
}
