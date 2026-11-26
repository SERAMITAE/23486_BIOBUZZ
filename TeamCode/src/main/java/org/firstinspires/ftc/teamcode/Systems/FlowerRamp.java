package org.firstinspires.ftc.teamcode.Systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.seramitae.ftc.hardware.Servo.ServoEx;


@Config
public class FlowerRamp {
    private final ServoEx servoEx;
    public static double DOWN = 0;
    public static double UP = 0;
    public FlowerRamp(HardwareMap HwMap)
    {
        servoEx = new ServoEx(HwMap , "Rampa Floare");
    }
    public void Down()
    {
        servoEx.setPosition(DOWN);
    }
    public void Up()
    {
        servoEx.setPosition(UP);
    }
    public boolean isUp()
    {
        if(servoEx.getPosition() == UP)
            return true;
        else return false;
    }
    public boolean isDown()
    {
        if(servoEx.getPosition() == DOWN)
            return true;
        else return false;
    }
}

