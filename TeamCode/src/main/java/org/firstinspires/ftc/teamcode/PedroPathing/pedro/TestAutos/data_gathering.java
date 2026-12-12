package org.firstinspires.ftc.teamcode.PedroPathing.pedro.TestAutos;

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

import org.firstinspires.ftc.teamcode.PedroPathing.pedro.Constants;

@Autonomous(name = "data_gathering", group = "Autonomous")
public class data_gathering extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(61.5, 15, 90);
    private final Pose path1 = poseFactory.of(61.5, 15, 90);
    private final Pose path1Control1 = poseFactory.of(0, 15.7466, 0);
    private final Pose path1Control2 = poseFactory.of(0, 116.2121, 0);
    private final Pose path1Control3 = poseFactory.of(23.7636, 141.5, 0);
    private final Pose path1Control4 = poseFactory.of(82.7608, 140.2347, 0);
    private final Pose path1Control5 = poseFactory.of(125.6857, 129.8398, 0);
    private final Pose path1Control6 = poseFactory.of(126.0782, 112.5943, 0);
    private final Pose path1Control7 = poseFactory.of(140.448, 28.9717, 0);
    private final Pose path1Control8 = poseFactory.of(109.8362, 17.8102, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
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
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1Control3, path1Control4, path1Control5, path1Control6, path1Control7, path1Control8, path1).linear(start, path1);
    }
}