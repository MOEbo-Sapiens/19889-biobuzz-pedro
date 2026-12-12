package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class AutoPath {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose s = poseFactory.of(57.5, 8, 90);
    private final Pose offTheWall = poseFactory.of(57.3106, 12.4879, 180);
    private final Pose offTheWallSegment1Start = poseFactory.of(57.3106, 12.4879, 90);
    private final Pose offTheWallSegment1End = poseFactory.of(57.3106, 12.4879, 180);
    private final Pose moveToWallBalls = poseFactory.of(20, 14, 177.6792);
    private final Pose collectWallBalls = poseFactory.of(13, 14.0942, 179.2294);

    public Path offTheWall() {
        return Paths.line(s, offTheWall).heading(Interpolator.piecewise().until(1, Interpolator.linear(offTheWallSegment1Start, offTheWallSegment1End)));
    }

    public Path moveToWallBalls() {
        return Paths.line(offTheWall, moveToWallBalls).tangent();
    }

    public Path collectWallBalls() {
        return Paths.line(moveToWallBalls, collectWallBalls).tangent().with(Constants.foresightConfig.maxVelocityConstraint.at( 40.0),
                Constants.foresightConfig.maxAccelerationConstraint.at(50.0));
    }

    public Pose start() {
        return s;
    }
}
