package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Systems.FlowerRamp;
import org.firstinspires.ftc.teamcode.Systems.Intake;
import org.firstinspires.ftc.teamcode.Systems.Shooter.Pollen.ShooterPollen;
import org.firstinspires.ftc.teamcode.Systems.Shooter.Turret;
import org.firstinspires.ftc.teamcode.Systems.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.AimTargets;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

@Config
public class Robot {
    public final Follower follower;
    private final Timer loop = new Timer();
    private final Intake intake;
    private final FlowerRamp ramp;
    private final Transfer transfer;
    //private final Turret turret;
    AimTargets a;
    ShooterPollen sp;
    public double loops = 0, lastLoop = 0, loopTime = 0;
    public static double POWERPOLLEN = 2000, HOODPOLLEN = .7;

    public Robot(HardwareMap hardwareMap) {

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        ramp = new FlowerRamp(hardwareMap);

        ramp.Up();
        transfer = new Transfer(hardwareMap);
        //turret = new Turret(servo);
        loop.reset();
        sp = new ShooterPollen(hardwareMap);
        update();
    }

    public void update() {
        loops++;

        if (loops > 10) {
            double now = loop.milliseconds();
            loopTime = (now - lastLoop) / loops;
            lastLoop = now;
            loops = 0;
        }
        follower.update();
        sp.periodic();
        //turret.update();
    }

    public void drive(Gamepad gamepad, double power) {
        if (gamepad.left_trigger_pressed) {
            power = power / 2;
        }
        follower.manual(gamepad.left_stick_y * power, gamepad.left_stick_x * power, gamepad.right_stick_x * power);
    }

    public void intake(Gamepad gamepad, double power, boolean canIntake) {
        if (canIntake == false) {
            if (gamepad.left_bumper) {
                {
                    intake.SpinOut();
                    transfer.SpinOut();
                }
            } else if (gamepad.right_bumper) {
                {
                    intake.SpinIn();
                    transfer.SetPower(0.2);
                }
            } else if (gamepad.b) {
                intake.Stop();
                transfer.Stop();
            }
            if (gamepad.dpadDownWasPressed()) {
                ramp.Down();
            } else if (gamepad.dpadUpWasPressed()) {
                ramp.Up();
            }
        } else {
            intake.Stop();
        }
    }

    public void shoot(Gamepad gamepad, Gamepad g2) {
        if (gamepad.y) {
            sp.shoot(POWERPOLLEN, HOODPOLLEN);
            if (sp.atTarget()) {
                transfer.SetPower(1);
                sp.opengate();
                intake.SpinIn();
            }
        }
        if (gamepad.b) {
            sp.closegate();
            transfer.SetPower(0);
        }
        if (g2.dpadUpWasPressed()) {
            POWERPOLLEN = POWERPOLLEN + 50;
        }
        if (g2.dpadDownWasPressed()) {
            POWERPOLLEN = POWERPOLLEN - 50;
        }

    /*public void turretControl(Gamepad g , Pose robotPose){
        if(g.yWasPressed()){
            turret.activate();
            turret.faceWithVelocityCompensation(follower.pose() , a.target(robotPose) , follower.velocity().toVector2D());
        }
    }*/
    }
}
