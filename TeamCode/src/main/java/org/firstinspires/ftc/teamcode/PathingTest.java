package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.opmodes.TeleOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class PathingTest extends LinearOpMode {

    DcMotorEx intake1;
    DcMotorEx intake2;
    DcMotorEx shooter;
    Servo stopperServo;
    Servo flowerServo;
    AutoPath path = new AutoPath();
    // Autonomous routine


    private Follower follower;

     private final PoseFactory poseFactory = PoseFactory.degrees();


     private Command shooterOn = instant(() -> shooter.setVelocity(-1650));
     private Command shooterOff = instant(() -> shooter.setVelocity(0));
     private Command intake1On = instant(() -> intake1.setPower(1));
     private Command intake2On = instant(() -> intake2.setPower(1));

     private Command intake1Off = instant(() -> intake1.setPower(0));
     private Command intake2Off = instant(() -> intake2.setPower(0));
     private Command pause = waitMs(3000);

     private Command pause2 = waitMs(3000);

    private Command pause3 = waitMs(1500);

     private Command openShooter = instant(() -> stopperServo.setPosition(.7));

    private Command closeShooter = instant(() -> stopperServo.setPosition(.52));
     // Autonomous routine
     public Command autoRoutine() {
         return sequential(
                 shooterOn,
                 openShooter,
                 pause2,
                 intake1On,
                 intake2On,
                 pause,
                 intake1Off,
                 intake2Off,
                 shooterOff,
                 closeShooter,
                 follow(follower, path.offTheWall()),
                 follow(follower, path.moveToWallBalls()),
                 intake1On,
                 intake2On,
                 follow(follower, path.collectWallBalls()),
                 pause3,
                 intake1Off,
                 intake2Off

         );
     }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(path.start());
        follower.update();

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");

        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        flowerServo = hardwareMap.get(Servo.class, "flowerServo");

        stopperServo = hardwareMap.get(Servo.class, "stopperServo");

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}
