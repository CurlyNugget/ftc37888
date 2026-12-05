package org.firstinspires.ftc.teamcode.meet1shi.AutoRuns;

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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoTesting", group = "Autonomous")
public class AutoTesting extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85.6264, 132.4468, 270);
    private final Pose shoot1 = poseFactory.of(119.75, 116.75, 0);
    private final Pose run1 = poseFactory.of(116.75, 132.75, 0);
    private final Pose intake1 = poseFactory.of(133.75, 132.75, 0);
    private final Pose back1 = poseFactory.of(125.75, 131.75, 0);
    private final Pose intake2 = poseFactory.of(134.75, 131.75, 0);
    private final Pose shoot2Start = poseFactory.of(134.75, 131.75, 0);
    private final Pose shoot2 = poseFactory.of(85.75, 16.75, 90);
    private final Pose shoot2Control1 = poseFactory.of(49.75, 100.75, 0);
    private final Pose shoot2Control2 = poseFactory.of(75.75, 40.75, 0);
    private final Pose parkStart = poseFactory.of(85.75, 16.75, 90);
    private final Pose park = poseFactory.of(127.75, 21.75, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            follow(follower, shoot1()),
            follow(follower, run1()),
            follow(follower, intake1()),
            follow(follower, back1()),
            follow(follower, intake2()),
            follow(follower, shoot2()),
            follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        Constants.lastAutoPose = follower.pose();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            Constants.lastAutoPose = follower.pose();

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

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path run1() {
        return Paths.line(shoot1, run1).constant(run1);
    }

    public Path intake1() {
        return Paths.line(run1, intake1).constant(intake1);
    }

    public Path back1() {
        return Paths.line(intake1, back1).constant(back1);
    }

    public Path intake2() {
        return Paths.line(back1, intake2).constant(intake2);
    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2Control2, shoot2).linear(shoot2Start, shoot2);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
