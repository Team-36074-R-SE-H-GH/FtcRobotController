

/*  This auto is for the red side, When the robot starts on the hive up side, and faces away
and the robot shoots, then gets flower closest to it and goes to the other side to shoot
and then parks.

Fix Shoot Function
 */









package org.firstinspires.ftc.teamcode.PedroPathing.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.PedroPathing.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(
        name = "RedSideHiveDownThroughHive",
        group = "Autonomous"
)

public class RedSideHiveDownThroughHive extends LinearOpMode {

    private Follower follower;

    private DcMotorEx pollen_shooter;
    private DcMotor intake;
    private DcMotor indexer;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Shooter target velocity (encoder ticks per second)
    public static double pollenShooterTargetTPS = 1370;

    // Starting position
    private final Pose start =
            poseFactory.of(60.062, 133.207, 90);

    // Path positions
    private final Pose path1 =
            poseFactory.of(57.9116, 125.1263, 90);

    private final Pose point2 =
            poseFactory.of(46.9568, 127.4685, 90);

    private final Pose point2Control1 =
            poseFactory.of(47.2556, 86.3117, 0);

    private final Pose point3Start =
            poseFactory.of(46.9568, 127.4685, 90);

    private final Pose point3 =
            poseFactory.of(56.8311, 15.5415, 270);

    private final Pose point3Control1 =
            poseFactory.of(69.4778, 114.8003, 0);

    private final Pose point4 =
            poseFactory.of(10.3853, 96.7148, 270);

    private final Pose point4Control1 =
            poseFactory.of(9.4514, 19.7431, 0);


    // ----------------------------------
    // WAIT COMMAND
    // ----------------------------------

    public Command WaitMilliseconds(long milliseconds) {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> timer.reset())
                .setDone(() -> timer.milliseconds() >= milliseconds);
    }


    // ----------------------------------
    // INDEXER FORWARD
    // ----------------------------------

    public Command runIndexerForward() {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> timer.reset())
                .setExecute(() -> indexer.setPower(0.4))
                .setDone(() -> timer.seconds() >= 1)
                .setEnd(endCondition -> indexer.setPower(0))
                .requiring(indexer);
    }


    // ----------------------------------
    // INDEXER BACKWARD
    // ----------------------------------

    public Command runIndexerBackward() {

        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> timer.reset())
                .setExecute(() -> indexer.setPower(-0.4))
                .setDone(() -> timer.seconds() >= 1)
                .setEnd(endCondition -> indexer.setPower(0))
                .requiring(indexer);
    }


    // ----------------------------------
    // SHOOT COMMAND
    // ----------------------------------

    public Command ShootBall() {

        return sequential(

                // Start shooter
                Command.build()
                        .setStart(() ->
                                pollen_shooter.setVelocity(
                                        pollenShooterTargetTPS
                                )
                        )
                // Allow shooter to reach speed
                        .setDone(() ->
                                Math.abs(pollen_shooter.getVelocity()
                                        - pollenShooterTargetTPS) < 20
                        ),

                // Feed balls into shooter
                runIndexerForward(),

                // Turn shooter off
                Command.build()
                        .setStart(() ->
                                pollen_shooter.setVelocity(0)
                        )
                        .setDone(() -> true),

                // Reverse indexer
                runIndexerBackward()

        );
    }


    // ----------------------------------
    // AUTONOMOUS ROUTINE
    // ----------------------------------

    public Command autoRoutine() {

        return sequential(

                follow(follower, path1()),

                ShootBall(),

                follow(follower, path2()),

                follow(follower, path3()),

                follow(follower, path4())

        );
    }


    // ----------------------------------
    // RUN AUTONOMOUS
    // ----------------------------------

    @Override
    public void runOpMode() {

        Scheduler.reset();

        // Hardware initialization
        indexer = hardwareMap.get(
                DcMotor.class, "indexer"
        );

        intake = hardwareMap.get(
                DcMotor.class, "intake"
        );

        pollen_shooter = hardwareMap.get(
                DcMotorEx.class, "pollen_shooter"
        );

        // Reset shooter encoder
        pollen_shooter.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        pollen_shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        // Initialize PedroPathing
        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        // Initial telemetry
        telemetry.addLine("Autonomous Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // Start intake after autonomous begins
        intake.setPower(0.7);

        // Start autonomous routine
        schedule(autoRoutine());

        // Main loop
        while (opModeIsActive()) {

            follower.update();

            Scheduler.execute();

            // Robot position
            telemetry.addData(
                    "X", follower.pose().x()
            );

            telemetry.addData(
                    "Y", follower.pose().y()
            );

            telemetry.addData(
                    "Heading", follower.pose().heading()
            );

            // Path information
            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path Number",
                        follower.pathIndex()
                );
            }

            telemetry.addData(
                    "Shooter Velocity",
                    pollen_shooter.getVelocity()
            );

            telemetry.update();
        }

        // Stop all motors when autonomous ends
        pollen_shooter.setVelocity(0);
        indexer.setPower(0);
        intake.setPower(0);
    }


    // ----------------------------------
    // PATH 1
    // ----------------------------------

    public Path path1() {

        return Paths.line(start, path1)
                .constant(path1);
    }


    // ----------------------------------
    // PATH 2
    // ----------------------------------

    public Path path2() {

        return Paths.curve(
                path1,
                point2Control1,
                point2
        ).constant(point2);
    }


    // ----------------------------------
    // PATH 3
    // ----------------------------------

    public Path path3() {

        return Paths.curve(
                point3Start,
                point3Control1,
                point3
        ).linear(point3Start, point3);
    }


    // ----------------------------------
    // PATH 4
    // ----------------------------------

    public Path path4() {

        return Paths.curve(
                point3,
                point4Control1,
                point4
        ).constant(point4);
    }

}
