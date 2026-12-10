package org.firstinspires.ftc.teamcode.Systems;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.seramitae.ftc.hardware.Motor.Motor;
import org.seramitae.ftc.hardware.Motor.MotorEx;

@Config
public class Transfer {
    DcMotor m ;
    public static double INPOWER = 0 , OUTPOWER = -1;
    public Transfer(HardwareMap H)
    {
        m = H.get(DcMotor.class, "t");
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void SetPower(double power)
    {
        m.setPower(power);
    }
    public void SpinIn()
    {
        m.setPower(INPOWER);
    }
    public void SpinOut()
    {
        m.setPower(OUTPOWER);
    }
    public void Stop()
    {
        m.setPower(0);
    }
}
