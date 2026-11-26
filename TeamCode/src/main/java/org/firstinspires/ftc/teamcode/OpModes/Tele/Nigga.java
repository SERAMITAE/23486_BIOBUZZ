package org.firstinspires.ftc.teamcode.OpModes.Tele;

import com.pedropathing.controllers.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.seramitae.ftc.hardware.Motor.Motor;
import org.seramitae.ftc.hardware.Motor.MotorEx;


@TeleOp(name = "Nigga" , group = "Test")
public class Nigga extends OpMode {

    MotorEx motor;


    @Override
    public void init()
    {
        motor = new MotorEx(hardwareMap , "FL");
        motor.setRunMode(Motor.RunMode.RawPower);
        motor.resetEncoder();
    }
    public void loop()
    {
        motor.setPower(0.65);
        telemetry.addData("Power" , motor.getPower());
    }
}
