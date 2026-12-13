package org.firstinspires.ftc.teamcode.PedroPathing.pedro.LM2Autos;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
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
@Autonomous(name = "UpThroughHive", group = "Autonomous")
public class UpThroughHive extends LinearOpMode{

    private Follower follower;
    private DcMotorEx pollen_shooter = null;
    private DcMotor indexer;
    private DcMotor intake = null;
    private Servo left_servo = null;
    private Servo right_servo = null;
    private final double targettps = 1400;
    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(47.6386, 112.9674, 270);
    private final Pose path1Control1 = poseFactory.of(75.9701, 114.8086,0);
    private final Pose path1Segment1Heading = poseFactory.of(47.6386, 112.9674, 90);
    private final Pose path1Segment2Start = poseFactory.of(47.6386, 112.9674, 90);
    private final Pose path1Segment2End = poseFactory.of(47.6386, 112.9674, 90);
    private final Pose path1Segment3Start = poseFactory.of(47.6386, 112.9674, 90);
    private final Pose path1Segment3End = poseFactory.of(47.6386, 112.9674, 90);
    private final Pose point2 = poseFactory.of(47.7244, 127.4049, 90);
    private final Pose point3 = poseFactory.of(59.0495, 133.1911, 90);
    private final Pose point3Control1 = poseFactory.of(59.7889, 103.6521, 0);
    private final Pose point4 = poseFactory.of(12.613, 119.2656, 180);
    private final Pose point4Control1 = poseFactory.of(72.4888, 119.5707, 0);
    private final Pose point4Segment1Start = poseFactory.of(12.613, 119.2656, 90);
    private final Pose point4Segment1End = poseFactory.of(12.613, 119.2656, 90);
    private final Pose point4Segment2Start = poseFactory.of(12.613, 119.2656, 90);
    private final Pose point4Segment2End = poseFactory.of(12.613, 119.2656, 180);

    public Command readyFlywheel(double idealPower) /* runs the flywheel after a delay so the ball can go down a bit before going up*/ {
        ElapsedTime flywheelTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    flywheelTimer.reset();
                })
                .setDone(()-> flywheelTimer.milliseconds() >= 1000)
                .setEnd(endCondition-> {
                    pollen_shooter.setVelocity(targettps);
                })
                .requiring(pollen_shooter);}

    public Command runIndexer() /* runs the indexer down a bit so the balls aren't touching the flywheel while it ramps up and then sends them back up*/ {
        ElapsedTime indexerTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    indexerTimer.reset();
                    indexer.setPower(1.0);})
                .setDone(() ->  indexerTimer.milliseconds() >= 800)
                .setEnd(endCondition -> indexer.setPower(-1.0))
                .requiring(indexer);
    }
    Command shoot(double ShootingPower) /* runs both commands in parallel*/ {
        return parallel(
                runIndexer(),
                readyFlywheel(ShootingPower)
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
    public Command movewhileflowerthingup(){
        return parallel(
                follow(follower,path3()),
                moveflowerthingup()
        );
    }
    public Command stopPollenShooter(){
        return Command.build()
                .setStart(() -> pollen_shooter.setVelocity(0))
                .setDone(() -> true);
    }
    public Command wait_time(double seconds){
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(()-> timer.reset())
                .setDone(() -> timer.seconds() >= seconds)
                .requiring(seconds);

    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).heading(Interpolator.piecewise().until(0.3755, Interpolator.constant(path1Segment1Heading)).until(0.8271, Interpolator.linear(path1Segment2Start, path1Segment2End)).until(1, Interpolator.linear(path1Segment3Start, path1Segment3End)));
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).constant(point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).heading(Interpolator.piecewise().until(0.6431, Interpolator.linear(point4Segment1Start, point4Segment1End)).until(1, Interpolator.linear(point4Segment2Start, point4Segment2End)));
    }

    public Command autoRoutine(){
        return sequential(
                readyFlywheel(1500),
                runIndexer(),
                wait_time(6),
                stopPollenShooter(),
                follow(follower,path1()),
                moveflowerthingdown(),
                wait_time(0.5),
                race(
                        follow(follower,path2()),
                        wait_time(3)
                ),
                movewhileflowerthingup(),
                readyFlywheel(1500),
                runIndexer(),
                wait_time(6),
                stopPollenShooter(),
                stopPollenShooter(),
                follow(follower,path4())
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

        while (opModeIsActive()) {
            follower.update();
            intake.setPower(0.7);
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("hello everyone","is this thing on");

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}


