package org.firstinspires.ftc.teamcode.meet1shi.AutoRuns;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoStraight", group = "Autonomous")
public class AutoStraight extends LinearOpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start at (0, 0) facing 0 degrees (forward along X axis)
    private final Pose start = poseFactory.of(0, 0, 0);
    // Drive 48 inches forward along X axis
    private final Pose forwardPose = poseFactory.of(48, 0, 0);

    public Command autoRoutine() {
        Path forwardPath = Paths.line(start, forwardPose).constant(forwardPose);
        Path backwardPath = Paths.line(forwardPose, start).constant(start);
        return sequential(
                follow(follower, forwardPath),
                follow(follower, backwardPath)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            if (follower.currentPath() != null) {
                telemetry.addData("Distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path index", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}
