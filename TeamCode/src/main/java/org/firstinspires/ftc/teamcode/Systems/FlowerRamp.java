package org.firstinspires.ftc.teamcode.Systems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.seramitae.ftc.hardware.Servo.ServoEx;
import org.seramitae.ftc.hardware.Servo.ServoGroup;


@Config
public class FlowerRamp {
    private final ServoEx servostanga , servodreapta;
    private final ServoGroup group;
    public static double DOWN = .6;
    public static double UP = 1 ;
    public FlowerRamp(HardwareMap HwMap)
    {
        servodreapta = new ServoEx(HwMap , "Sdreapta");
        servostanga = new ServoEx(HwMap, "Sstanga");
        servostanga.setInverted(true);
        group = new ServoGroup(servodreapta , servostanga);
    }
    public void Down()
    {
        group.setPosition(DOWN);
    }
    public void Up()
    {
        group.setPosition(UP);
    }
    public boolean isUp()
    {
        if(group.getPosition() == UP)
            return true;
        else return false;
    }
    public boolean isDown()
    {
        if(group.getPosition() == DOWN)
            return true;
        else return false;
    }
}

