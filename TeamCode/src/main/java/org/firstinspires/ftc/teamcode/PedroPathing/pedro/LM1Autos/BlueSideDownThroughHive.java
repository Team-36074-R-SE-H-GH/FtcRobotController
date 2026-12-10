package org.firstinspires.ftc.teamcode.PedroPathing.pedro.LM1Autos;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.sun.tools.javac.code.Attribute;

import org.firstinspires.ftc.teamcode.PedroPathing.pedro.Constants;
import org.firstinspires.ftc.teamcode.teleops.AprilTagWebcam;


@Autonomous(name = "BlueSideDownThroughHive", group = "Autonomous")
public class BlueSideDownThroughHive extends LinearOpMode {

    private Follower follower;
    public DcMotorEx pollen_shooter = null;
    private DcMotor indexer = null;
    private DcMotor intake = null;
    private Servo left_servo = null;
    private Servo right_servo = null;

    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(81.6406, 9.0879, -90);
    private final Pose path1 = poseFactory.of(81.7498, 17.1219, -90);
    private final Pose point2Start = poseFactory.of(81.7498, 17.1219, -90);
    private final Pose point2 = poseFactory.of(93.3973, 22.0728, -90);
    private final Pose point3Start = poseFactory.of(93.3973, 22.0728, -90);
    private final Pose point3 = poseFactory.of(93.5034, 12.3366, 270);
    private final Pose point4Start = poseFactory.of(93.5034, 12.3366, -90);
    private final Pose point4 = poseFactory.of(83.5716, 127.9219, 90);
    private final Pose point4Control1 = poseFactory.of(52.0425, 34.0316, 0);
    private final Pose point5 = poseFactory.of(131.5082, 38.274, -74.1709);
    private final Pose point5Control1 = poseFactory.of(113.8368, 100.6023, 0);
    // Autonomous routine
    public Command runIndexerForward() {

        return Command.build()
                .setStart(() -> indexer.setPower(-0.8))
                .setDone(() -> true);

    }
    public Command runIndexerBackward() {

        return Command.build()
                .setStart(() -> indexer.setPower(0.8))
                .setDone(() -> true);
    }
    public Command startPollenShooter(){
        return Command.build()
                .setStart(() -> pollen_shooter.setVelocity(1600))
                .setDone(() -> true);
    }
    public Command stopPollenShooter(){
        return Command.build()
                .setStart(() -> pollen_shooter.setVelocity(0))
                .setDone(() -> true);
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

    public Command wait_until_tippedrs() {
        boolean[] is_down = {false};

        return Command.build()
                .setExecute(() -> {
                    aprilTagWebcam.update();
                    is_down[0] = aprilTagWebcam.is_red_scoring_down();
                })
                .setDone(() -> is_down[0]);
    }
    public Command wait_until_tippedra() {
        boolean[] is_down = {false};

        return Command.build()
                .setExecute(() -> {
                    aprilTagWebcam.update();
                    is_down[0] = aprilTagWebcam.is_red_audience_down();
                })
                .setDone(() -> is_down[0]);
    }

    public Command wait_until_tippedbs() {
        boolean[] is_down = {false};

        return Command.build()
                .setExecute(() -> {
                    aprilTagWebcam.update();
                    is_down[0] = aprilTagWebcam.is_blue_scoring_down();
                })
                .setDone(() -> is_down[0]);
    }

    public Command wait_until_tippedba() {
        boolean[] is_down = {false};

        return Command.build()
                .setExecute(() -> {
                    aprilTagWebcam.update();
                    is_down[0] = aprilTagWebcam.is_blue_audience_down();
                })
                .setDone(() -> is_down[0]);
    }
    public Command wait_time(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> timer.reset())
                .setDone(() -> timer.seconds() >= seconds);


    }






    public Command autoRoutine() {
        return sequential(
                wait_until_tippedba(),
                startPollenShooter(),
                wait_time(4),
                runIndexerForward(),
                wait_time(6),
                stopPollenShooter(),
                follow(follower, path1()),
                moveflowerthingdown(),
                follow(follower, path2()),
                race(
                        follow(follower, path3()),
                        wait_time(1)
                        ),
                follow(follower, path4()),
                moveflowerthingup(),
                wait_until_tippedbs(),
                startPollenShooter(),
                wait_time(4),
                runIndexerForward(),
                wait_time(7),
                stopPollenShooter(),
                follow(follower, path5())

        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        aprilTagWebcam.init(hardwareMap, telemetry);
        pollen_shooter = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        indexer = hardwareMap.get(DcMotor.class, "indexer");
        intake = hardwareMap.get(DcMotor.class, "intake");
        left_servo = hardwareMap.get(Servo.class, "left_servo");
        right_servo = hardwareMap.get(Servo.class, "right_servo");
        intake.setPower(0.7);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        aprilTagWebcam.update();
        pollen_shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollen_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        left_servo.setPosition(1);
        right_servo.setPosition(0);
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
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).tangent();
    }
}
