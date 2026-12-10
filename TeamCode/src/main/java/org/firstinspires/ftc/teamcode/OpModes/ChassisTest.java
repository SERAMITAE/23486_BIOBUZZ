package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "chassis")
public class ChassisTest extends OpMode {
    Follower f;
    @Override
    public void init()
    {
        f = Constants.create(hardwareMap);
    }
    @Override
    public void loop()
    {
        f.manual(gamepad1.left_stick_y , gamepad1.left_stick_x , gamepad1.right_stick_x );
        f.update();
    }
}
