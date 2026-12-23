package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Path Test 24in", group = "Tuning")
public class PathTest extends LinearOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose a = poseFactory.of(24, 24, 0);   // start, facing +x
    private final Pose b = poseFactory.of(48, 24, 0);   // 24 in straight ahead

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(a);
        follower.update();

        // Before start: the pose should sit still. If it drifts, localization is the problem.
        while (!isStarted() && !isStopRequested()) {
            follower.update();
            telemetry.addLine("Place robot facing +x. Pose should NOT drift while still.");
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }

        waitForStart();
        schedule(follow(follower, Paths.line(a, b).linear(a, b)));

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.pose().heading()));
            if (follower.currentPath() != null) {
                telemetry.addData("Distance remaining", follower.distanceToEndpoint());
            }
            telemetry.update();
        }
    }
}