package org.firstinspires.ftc.teamcode.TeleOps;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.systems.Shooter;


@TeleOp(name = "shooter Control", group = "TeleOp")
@Config
public class ShooterCheck extends LinearOpMode {
    public static double targetVel = 2000;

    Shooter shooter;
    // Range is : 0.64 - closed, 0.57 - open
    final double closed = 0.64;
    final double open = 0.57;
    public static double hoodPosition;
    public static double aimingFraction = 0;
    @Override
    public void runOpMode() throws InterruptedException {
        // Before loop
        Servo aimingServo = hardwareMap.get(Servo.class, "hoodServo");
//        double newPosition;

        shooter = new Shooter(this);
        shooter.setShotingPower(0);

        waitForStart();
        while (opModeIsActive()){
            shooter.shooterPID(targetVel);
            if (gamepad1.triangle){targetVel = 2000;}
            if (gamepad1.cross){targetVel = 1000;}
            if (gamepad1.circle){targetVel = 1500;}

            if (gamepad1.square){
                shooter.setShotingPower(0);
            }

//            newPosition = closed - aimingFraction*(closed - open);
            aimingServo.setPosition(Shooter.UP);
        }
    }
}