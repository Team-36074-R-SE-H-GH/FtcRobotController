package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.*;

import org.firstinspires.ftc.teamcode.testing.InterpolatingTreeMap;

public class SharedCode {
    //callable method, static
    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotorEx pollen_shooter = null;
    //private DcMotorEx nectar_shooter = null;
    private DcMotor indexer = null;

    public static double FlywheelTPS = 1400;
    private IMU imu;
    public static InterpolatingTreeMap shooterTable = new InterpolatingTreeMap();
    public static Command readyFlywheel(DcMotorEx pollen_shooter) /* runs the flywheel after a delay so the ball can go down a bit before going up*/ {
        ElapsedTime flywheelTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    flywheelTimer.reset();
                })
                .setExecute(() -> {
                    shooterTable.put(15.0, 1500.0);
                    shooterTable.put(42.0, 1500.0);
                    shooterTable.put(30.0, 1500.0);
                })
                .setDone(()-> flywheelTimer.milliseconds() >= 100)
                .setEnd(endCondition-> {
                    pollen_shooter.setVelocity(shooterTable.get(30));
                })
                .requiring(pollen_shooter);}

    public static Command runIndexer(DcMotor indexer) /* runs the indexer down a bit so the balls aren't touching the flywheel while it ramps up and then sends them back up*/ {
        ElapsedTime indexerTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    indexerTimer.reset();
                    indexer.setPower(1.0);})
                .setDone(() ->  indexerTimer.milliseconds() >= 800)
                .setEnd(endCondition -> indexer.setPower(-1.0))
                .requiring(indexer);
    }
    public static Command shoot(DcMotorEx pollen_shooter, DcMotor indexer) /* runs both commands in parallel*/ {
        return parallel(
                runIndexer(indexer),
                readyFlywheel(pollen_shooter)
        );
    }

}
