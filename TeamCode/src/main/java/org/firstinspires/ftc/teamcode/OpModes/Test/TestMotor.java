package org.firstinspires.ftc.teamcode.OpModes.Test;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "MotorTester" , group = "BasicTest")
public class TestMotor extends LinearOpMode {
    public static String servoName = "";
    public static double position = 0.0;
    @Override
    public void runOpMode() throws InterruptedException{
        DcMotor servo = hardwareMap.get(DcMotor.class , servoName);
        waitForStart();
        while (opModeIsActive())
        {
            servo.setPower(position);
            telemetry.addData("position" , position);
            telemetry.update();
        }
    }
}