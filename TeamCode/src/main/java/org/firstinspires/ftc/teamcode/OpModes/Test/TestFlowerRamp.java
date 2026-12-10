package org.firstinspires.ftc.teamcode.OpModes.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Systems.FlowerRamp;


@Config
@TeleOp(name = "Test Flower Ramp", group = "Test")
public class TestFlowerRamp extends LinearOpMode {

    @Override
    public void runOpMode() {

        FlowerRamp flowerRamp = new FlowerRamp(hardwareMap);

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                flowerRamp.Down();
            }

            if (gamepad1.b) {
                flowerRamp.Up();
            }

            telemetry.addData("Position",
                    flowerRamp.isUp() ? "UP" :
                            flowerRamp.isDown() ? "DOWN" : "UNKNOWN");

            telemetry.addData("UP Position", FlowerRamp.UP);
            telemetry.addData("DOWN Position", FlowerRamp.DOWN);

            telemetry.update();
        }
    }
}