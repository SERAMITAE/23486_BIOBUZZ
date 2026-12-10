
package org.firstinspires.ftc.teamcode.Systems.Shooter;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.MotionProfile;


public class Turret {

    public static double timeOfFlight = 0.7;

    public static double maxVelocity = 2.0;
    public static double maxAcceleration = 6.0;
    public static double maxDeceleration = 6.0;

    private Servo servo;

    private MotionProfile profile;

    private double startPos = 0.5;
    private double targetPos = 0.5;

    public boolean activated = false;

    public Turret(Servo servo) {
        this.servo = servo;

        profile = new MotionProfile(
                maxVelocity,
                maxAcceleration,
                maxDeceleration
        );
    }

    public void faceWithVelocityCompensation(
            Pose targetPose,
            Pose robotPose,
            Vector2D robotVelocity
    ) {

        double vx = robotVelocity.x();
        double vy = robotVelocity.y();

        double compensatedX = targetPose.x() - vx * timeOfFlight;
        double compensatedY = targetPose.y() - vy * timeOfFlight;

        double angleToTarget = Math.atan2(
                compensatedY - robotPose.y(),
                compensatedX - robotPose.x()
        );

        double turretAngle = normalizeAngle(
                angleToTarget - robotPose.heading()
        );

        double angleDeg = Math.toDegrees(turretAngle);

        if (angleDeg > 180) angleDeg = 180;
        if (angleDeg < -180) angleDeg = -180;

        targetPos = 0.5 - (angleDeg / 180.0);
    }

    public void update() {

        if (!activated) return;

        double distance = targetPos - startPos;

        if (!profile.isTransitioning()) {
            profile.reset();
        }

        double motion = profile.calculate(Math.abs(distance));

        double newPos;

        if (distance >= 0)
            newPos = startPos + motion;
        else
            newPos = startPos - motion;

        servo.setPosition(newPos);

        if (profile.getState() == MotionProfile.State.FINISHED) {
            startPos = targetPos;
        }
    }

    public void activate() {
        activated = true;
    }

    public void idle() {
        activated = false;
        startPos = 0.5;
        targetPos = 0.5;
        servo.setPosition(0.5);
    }

    public static double normalizeAngle(double angleRadians) {
        double angle = angleRadians % (Math.PI * 2.0);

        if (angle <= -Math.PI) angle += Math.PI * 2.0;
        if (angle > Math.PI) angle -= Math.PI * 2.0;

        return angle;
    }
}
