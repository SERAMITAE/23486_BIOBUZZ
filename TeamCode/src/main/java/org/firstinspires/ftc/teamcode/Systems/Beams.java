package org.firstinspires.ftc.teamcode.Systems;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Beams {
    DigitalChannel pollen1, pollen2, nectar1;
    public Beams(HardwareMap h)
    {
        pollen1 = h.get(DigitalChannel.class,"p1");
        pollen2 = h.get(DigitalChannel.class,"p2" );
        nectar1 = h.get(DigitalChannel.class,"n1" );
    }
    public boolean detectPollen()
    {
        if(pollen1.getState() == true && pollen2.getState() == true)
            return  true;
        else return false;
    }
    public boolean detectNectar()
    {
        if(nectar1.getState() == true)
            return  true;
        else return false;
    }
}
