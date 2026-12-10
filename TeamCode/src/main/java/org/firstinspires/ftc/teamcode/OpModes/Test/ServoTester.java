package org.firstinspires.ftc.teamcode.OpModes.Test;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "TestServo" , group = "BasicTest")
public class ServoTester extends LinearOpMode {
    public static String servoName = "HoodNectar";
    public static double position = 0.0;
    @Override
    public void runOpMode() throws InterruptedException{
        Servo servo = hardwareMap.get(Servo.class , servoName);
        waitForStart();
        while (opModeIsActive())
        {
            servo.setPosition(position);
            telemetry.addData("position" , position);
            telemetry.update();
        }
    }
}