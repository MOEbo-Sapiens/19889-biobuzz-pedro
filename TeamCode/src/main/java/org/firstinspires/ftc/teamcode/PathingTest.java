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

import org.firstinspires.ftc.teamcode.opmodes.TeleOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class PathingTest extends LinearOpMode {

    DcMotorEx intake1;
    DcMotorEx intake2;
    DcMotorEx shooter;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 9.43, 90);
    private final Pose path1 = poseFactory.of(12.36, 95.3055, 98.2375);
    private final Pose path1Control1 = poseFactory.of(22.44509, 25.6395, 0);
    private final Pose path1Segment1Start = poseFactory.of(12.63, 95.3055, 90);
    private final Pose path1Segment1End = poseFactory.of(12.36, 95.3055, 135);
    private final Pose point2 = poseFactory.of(22.98, 102.1746, 70.4863);
    private final Pose point2Control1 = poseFactory.of(6.843, 56.6401, 0);
    private final Pose point3 = poseFactory.of(60.9503, 127.702, -5.5357);
    private final Pose point3Control1 = poseFactory.of(29.0591, 130.7929, 0);
    private final Pose point4 = poseFactory.of(122.0973, 93.526, -29.2016);
    private final Pose point5 = poseFactory.of(98.67, 17.9861, -107.2303);
    private final Pose point6 = poseFactory.of(124.4579, 113.598, 74.9057);
    private final Pose point7 = poseFactory.of(31.2406, 108.8818, -177.1037);
    private final Pose point8 = poseFactory.of(29.8601, 30.016, -91.0028);
    private final Pose point9 = poseFactory.of(100.6227, 28.2581, -1.423);
    private final Pose point10Start = poseFactory.of(100.6227, 28.2581, 0);
    private final Pose point10 = poseFactory.of(55.2477, 12.7623, 90);

    private Command shooterOn = instant(() -> shooter.setVelocity(-1650));
    private Command shooterOff = instant(() -> shooter.setVelocity(0));
    private Command intake1On = instant(() -> intake1.setPower(1));
    private Command intake2On = instant(() -> intake2.setPower(1));

    private Command intake1Off = instant(() -> intake1.setPower(0));
    private Command intake2Off = instant(() -> intake2.setPower(0));
    private Command pause = waitMs(2000);


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shooterOn,
                pause,
                intake1On,
                intake2On,
                pause,
                intake1Off,
                intake2Off,
                shooterOff,
                follow(follower, path1())


        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");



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

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).heading(Interpolator.piecewise().until(0.174, Interpolator.linear(path1Segment1Start, path1Segment1End)).until(1, Interpolator.tangent));
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).tangent();
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).tangent();
    }

    public Path path7() {
        return Paths.line(point6, point7).tangent();
    }

    public Path path8() {
        return Paths.line(point7, point8).tangent();
    }

    public Path path9() {
        return Paths.line(point8, point9).tangent();
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }
}
