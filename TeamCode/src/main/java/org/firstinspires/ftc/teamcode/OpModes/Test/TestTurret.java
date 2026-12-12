package org.firstinspires.ftc.teamcode.OpModes.Test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "TestTurret")
public class TestTurret extends OpMode {
    Servo servo;
    double POS = 0.5;
    @Override
    public void init()
    {
        servo = hardwareMap.get(Servo.class , "spt");
    }
    @Override
    public void loop()
    {
        if(gamepad1.dpadDownWasPressed())POS+=.1;
        if(gamepad1.dpadUpWasPressed())POS-=.1;
        servo.setPosition(POS);
        telemetry.addData("currentPose" , POS);
    }
}
