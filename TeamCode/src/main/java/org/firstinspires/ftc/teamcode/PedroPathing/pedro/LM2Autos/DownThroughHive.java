package org.firstinspires.ftc.teamcode.PedroPathing.pedro.LM2Autos;


/*  This auto is for the red side, When the robot starts on the hive up side, and faces away
and the robot shoots, then gets flower closest to it and goes to the other side to shoot
and then parks.

 */

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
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
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

@Autonomous(
        name = "DownThroughHive",
        group = "Autonomous"
)

public class DownThroughHive extends LinearOpMode {

    private Follower follower;
    private DcMotorEx pollen_shooter;
    private DcMotor intake;
    private DcMotor indexer;
    private Servo left_servo = null;
    private Servo right_servo = null;

    private final PoseFactory poseFactory = PoseFactory.degrees();



    // Shooter target velocity
    public static double pollenShooterTargetTPS = 1363.5;

    // Starting position
    private final Pose start =
            poseFactory.of(60.062, 133.207, 90);

    // Path positions
    private final Pose path1 =
            poseFactory.of(57.9116, 125.1263, 90);

    private final Pose point2 =
            poseFactory.of(46.9568, 130.7685, 98);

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

    // Wait command

    public Command WaitMilliseconds(long milliseconds) {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> timer.reset())
                .setDone(() -> timer.milliseconds() >= milliseconds);
    }

    // Indexer forward

    public Command runIndexerForward() {
        return Command.build()
                .setStart(() -> indexer.setPower(0.8))
                .setDone(() -> true);

    }
    //indexer backward
    public Command runIndexerBackward() {
        return Command.build()
                .setStart(() -> indexer.setPower(-0.8))
                .setDone(() -> true);
    }
    //turn indexer off (it's pretty obvious man)
    public Command turnIndexerOff() {
        return Command.build()
                .setStart(() -> indexer.setPower(0))
                .setDone(() -> true);
    }

    // Shoot command

    public Command ShootBall() {
        return sequential(
                // Start shooter
                Command.build()
                        .setStart(() ->
                                pollen_shooter.setVelocity(
                                        pollenShooterTargetTPS+30
                                )
                        )
                        // Allow shooter to reach speed
                        .setDone(() -> true),
//                        .setDone(() ->
//                                Math.abs(pollenShooterTargetTPS+10
//                                        - pollen_shooter.getVelocity())
//                                        < 40
//                        );

                WaitMilliseconds(2500),

                // Feed balls into shooter (intentionally backwards)
                runIndexerBackward(),

                Command.build()
                                .setStart(() ->
                                        pollen_shooter.setVelocity(
                                                pollenShooterTargetTPS
                                        ))
                .setDone(() -> true),

                WaitMilliseconds(2000),

                // Turn shooter off
                Command.build()
                        .setStart(() ->
                                pollen_shooter.setVelocity(0)
                        )
                        .setDone(() -> true),

                // turn off indexer
                turnIndexerOff()

        );
    }

    // Auto routine

    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                WaitMilliseconds(100),
                ShootBall(),
                moveflowerthingdown(),
                follow(follower, path2()),
                WaitMilliseconds(1000),
                ShootBall(),
                moveflowerthingup(),
                follow(follower, path3()),
                follow(follower, path4())

        );
    }
    public Command moveflowerthingdown() {
        return Command.build()
                .setStart(() -> {
                    left_servo.setPosition(0.2);
                    right_servo.setPosition(0.8);
                })
                .setDone(() -> true);
    }
    public Command moveflowerthingup() {
        return Command.build()
                .setStart(() -> {
                    left_servo.setPosition(1);
                    right_servo.setPosition(0);
                })
                .setDone(() -> true);
    }

    // Run auto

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

        left_servo = hardwareMap.get(
                Servo.class, "left_servo"
        );
        right_servo = hardwareMap.get(
                Servo.class, "right_servo"
        );

        pollen_shooter.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        pollen_shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        pollen_shooter.setDirection(REVERSE);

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


        // Start auto
        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();
            intake.setPower(0.7);

            Scheduler.execute();


            telemetry.addData(
                    "X", follower.pose().x()
            );

            telemetry.addData(
                    "Y", follower.pose().y()
            );

            telemetry.addData(
                    "Heading", follower.pose().heading()
            );

            // Path info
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

        // Stop motors
        pollen_shooter.setVelocity(0);
        indexer.setPower(0);
        intake.setPower(0);
    }

    // Path 1

    public Path path1() {

        return Paths.line(start, path1)
                .constant(path1);
    }

    // Path 2

    public Path path2() {

        return Paths.curve(
                path1,
                point2Control1,
                point2
        ).constant(point2);
    }

    // Path 3

    public Path path3() {

        return Paths.curve(
                point3Start,
                point3Control1,
                point3
        ).linear(point3Start, point3);
    }

    // Path 4

    public Path path4() {

        return Paths.curve(
                point3,
                point4Control1,
                point4
        ).constant(point4);
    }

}
