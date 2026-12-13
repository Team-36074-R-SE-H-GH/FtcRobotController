package org.firstinspires.ftc.teamcode.PedroPathing.pedro;

import com.bylazar.configurables.annotations.Configurable;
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

import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.AprilTagWebcam;
import org.firstinspires.ftc.teamcode.PedroPathing.pedro.Constants;
@Configurable
@Autonomous(name = "BlueSideDownAroundHive", group = "Autonomous")
public class BlueSideDownAroundHive extends LinearOpMode {

    private Follower follower;
    private DcMotorEx pollen_shooter = null;
    private DcMotor indexer;
    private DcMotor intake = null;
    private Servo left_servo = null;
    private Servo right_servo = null;
    private final double targettps = 1510;
    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();

    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(80.9764, 8.7961, 270);
    private final Pose path1 = poseFactory.of(80.7859, 14.6487, 270);
    private final Pose point2Start = poseFactory.of(80.7859, 14.6487, -90);
    private final Pose point2 = poseFactory.of(94.6319, 20.9322, -90);
    private final Pose point3 = poseFactory.of(94.7609, 16.6247, -88.2853);
    private final Pose point4Start = poseFactory.of(94.7609, 16.6247, -90);
    private final Pose point4 = poseFactory.of(83.5618, 129.3459, 90);
    private final Pose point4Control1 = poseFactory.of(141.5, 100.3038, 0);
    private final Pose point5 = poseFactory.of(132.5877, 52.4564, 122.5222);


    // Autonomous routine
    public Command runIndexerForward() {

        return Command.build()
                .setStart(() -> indexer.setPower(-0.8))
                .setDone(() -> true);

    }
    public Command stopIndexer() {

        return Command.build()
                .setStart(() -> indexer.setPower(0))
                .setDone(() -> true);
    }
    public Command startPollenShooter(){
        return Command.build()
                .setStart(() -> pollen_shooter.setVelocity(targettps))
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
    public Command wait_time(double seconds){
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(()-> timer.reset())
                .setDone(() -> timer.seconds() >= seconds)
                .requiring(seconds);

    }


    public Command autoRoutine() {
        return sequential(
                wait_until_tippedba(),
                startPollenShooter(),
                wait_time(7),
                runIndexerForward(),
                wait_time(6),
                stopPollenShooter(),
                follow(follower, path1()),
                follow(follower, path2()),
                wait_time(3),
                moveflowerthingdown(),
                wait_time(2),
                follow(follower, path3()),
                wait_time(3),
                moveflowerthingup(),
                follow(follower, path4()),
                runIndexerForward(),
                wait_time(6),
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
        pollen_shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        left_servo.setPosition(1);
        right_servo.setPosition(0);
        waitForStart();
        schedule(autoRoutine());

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
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }
}
