package org.firstinspires.ftc.teamcode.OpModes;


import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Systems.Beams;
import org.firstinspires.ftc.teamcode.Systems.Shooter.Pollen.ShooterPollen;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Config
@TeleOp(name = "Teleop" , group = "Teleops")
public class Tele extends OpMode {

    private Robot r;
    private Beams b;
    private ShooterPollen sp;
    public static double DRIVE_POWER = 1 , INTAKE_POWER = 1;
    public static int NPOLLEN = 0 , NNECTAR = 0;
    public static boolean ISFULL = false , ISDETECTED = false, LASTDETECTED = false, DETECTEDNECTAR = false, LASTDETECTEDNECTAR = false;
    @Override
    public void init()
    {
        b = new Beams(hardwareMap);
        r = new Robot(hardwareMap);
        sp = new ShooterPollen(hardwareMap);

        ISDETECTED = b.detectPollen();
    }

    @Override
    public void loop()
    {
        ISDETECTED = b.detectPollen();
        if(ISDETECTED == true && LASTDETECTED == false)
        {
            NPOLLEN++;
        }
        LASTDETECTED = ISDETECTED;
        DETECTEDNECTAR = b.detectNectar();
        if(DETECTEDNECTAR == true && LASTDETECTEDNECTAR == false){
            NNECTAR++;
        }
        LASTDETECTEDNECTAR = DETECTEDNECTAR;
        if(NPOLLEN == 4)
        {
            ISFULL = true;
        }
        telemetry.addData("VELOCITY" , sp.getVelocity());
        telemetry.addData("TARGET" , sp.getTarget());
        r.shoot(gamepad1, gamepad2);
        telemetry.addData("Balls" , NPOLLEN);
        r.intake(gamepad1, INTAKE_POWER, ISFULL);
        r.drive(gamepad1 , DRIVE_POWER);
        r.update();
    }
}
