
package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.aaravdhawan25.pidautotuner.PIDFController;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@Configurable
@TeleOp(name = "TrueNorth", group = "Linear OpMode")
public class TrueNorth extends LinearOpMode {

    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();

    private ElapsedTime runtime = new ElapsedTime();

    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;

    private DcMotorEx pollen_shooter = null;
    private DcMotorEx nectar_shooter = null;

    private DcMotor intake = null;
    private DcMotor indexer = null;

    private Servo left_servo = null;
    private Servo right_servo = null;

    private IMU imu;

    // Shooter targets
    public static double pollenShooterTargetTPS = 1388;
    public static double nectarShooterTargetTPS = 1400;

    // Manually copy these four gains from FTC-AutoTune telemetry
    public static double kP = 0.01880;
    public static double kI = 0.0;
    public static double kD = 0.00073;
    public static double kF = 0.000416;

    // Shooter PIDF controller
    private PIDFController shooterController;

    // Servo positions
    public static double leftservopos = 0.525;
    public static double rightservopos = 0.475;

    @Override
    public void runOpMode() {

        double max;

        aprilTagWebcam.init(hardwareMap, telemetry);

        // Hardware initialization
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        intake = hardwareMap.get(DcMotor.class, "intake");

        pollen_shooter = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        nectar_shooter = hardwareMap.get(DcMotorEx.class, "nectar_shooter");

        indexer = hardwareMap.get(DcMotor.class, "indexer");

        right_servo = hardwareMap.get(Servo.class, "right_servo");
        left_servo = hardwareMap.get(Servo.class, "left_servo");

        // Initialize PIDF controller with manually entered tuner gains
        shooterController = new PIDFController(kP, kI, kD, kF);
        shooterController.setOutputBounds(0.0, 1.0);

        // Motor directions
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        pollen_shooter.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        nectar_shooter.setDirection(DcMotor.Direction.REVERSE);

        // Shooter encoder initialization
        pollen_shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollen_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollen_shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        nectar_shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectar_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Drive braking
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // IMU initialization
        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        reset_yaw();

        // Initial telemetry
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        int intake_state = 0;
        int intake_toggled = 0;

        double drive_speed_max = 1;

        waitForStart();

        runtime.reset();

        boolean lastStart = false;

        while (opModeIsActive()) {

            aprilTagWebcam.update();

            AprilTagDetection id30 =
                    aprilTagWebcam.getTagBySpecificID(30);

            aprilTagWebcam.displayDetectionTelemetry(id30);

            // Joystick inputs
            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // Reset heading with START
            if (gamepad1.start && !lastStart) {
                imu.resetYaw();
            }

            lastStart = gamepad1.start;

            // Get heading in radians
            double heading = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.RADIANS);

            // Field-centric calculations
            double rotX = lateral * Math.cos(-heading)
                    - axial * Math.sin(-heading);

            double rotY = lateral * Math.sin(-heading)
                    + axial * Math.cos(-heading);

            rotX *= 1.1;

            // Normalize motor powers
            double denominator = Math.max(
                    Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx),
                    1.0
            );

            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            // Heading telemetry
            telemetry.addData("Heading (Degrees)", Math.toDegrees(heading));
            telemetry.addData("Forward", rotY);
            telemetry.addData("Strafe", rotX);
            telemetry.update();

            // Additional normalization
            max = Math.max(
                    Math.abs(frontLeftPower),
                    Math.abs(frontRightPower)
            );

            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }

            // Intake toggle
            if (gamepad1.right_trigger_pressed && intake_toggled == 0) {

                intake_toggled = 1;

                if (intake_state == 0) {
                    intake.setPower(1);
                    intake_state = 1;
                } else {
                    intake.setPower(0);
                    intake_state = 0;
                }

            } else if (!gamepad1.right_trigger_pressed) {
                intake_toggled = 0;
            }

            // Intake reverse
            if (gamepad1.right_bumper) {
                intake.setPower(-1);
            }

            // Slow drive
            if (gamepad1.left_stick_button) {
                drive_speed_max = 0.25;
            } else {
                drive_speed_max = 1;
            }

            // Shooter control
            if (gamepad1.dpad_right) {

                // Reverse shooter
                pollen_shooter.setVelocity(-600);

            } else if (gamepad1.b) {

                // Convert target TPS to RPM and use PIDF
                setShooterPID(
                        TuningConfig.toRPM(pollenShooterTargetTPS)
                );

            } else {

                pollen_shooter.setPower(0);
                nectar_shooter.setPower(0);

                shooterController.reset();
            }

            // Indexer control
            if (gamepad1.dpad_right) {
                indexer.setPower(-0.8);
            } else if (gamepad1.b) {
                indexer.setPower(0.8);
            } else {
                indexer.setPower(0);
            }

            // Servo control
            if (gamepad1.left_bumper) {

                left_servo.setPosition(leftservopos);
                right_servo.setPosition(rightservopos);

            } else {

                left_servo.setPosition(1);
                right_servo.setPosition(0);
            }

            // AprilTag alignment
            if (gamepad1.left_trigger_pressed) {

                if (aprilTagWebcam.apriltagangle(id30) < -5) {

                    frontLeftPower = 0.3;
                    backLeftPower = 0.3;
                    frontRightPower = -0.3;
                    backRightPower = -0.3;

                } else if (aprilTagWebcam.apriltagangle(id30) > 5) {

                    frontLeftPower = -0.3;
                    backLeftPower = -0.3;
                    frontRightPower = 0.3;
                    backRightPower = 0.3;

                } else {

                    frontLeftPower = 0;
                    backLeftPower = 0;
                    frontRightPower = 0;
                    backRightPower = 0;
                }
            }

            // Apply drive powers
            frontLeftDrive.setPower(frontLeftPower * drive_speed_max);
            frontRightDrive.setPower(frontRightPower * drive_speed_max);
            backLeftDrive.setPower(backLeftPower * drive_speed_max);
            backRightDrive.setPower(backRightPower * drive_speed_max);

            // Telemetry
            telemetry.addData("Status", "Run Time: " + runtime.toString());

            telemetry.addData(
                    "Front left/Right",
                    "%4.2f, %4.2f",
                    frontLeftPower,
                    frontRightPower
            );

            telemetry.addData(
                    "Back left/Right",
                    "%4.2f, %4.2f",
                    backLeftPower,
                    backRightPower
            );

            telemetry.addData("Current Max Speed", "%4.2f", drive_speed_max);

            telemetry.addData("Target TPS", pollenShooterTargetTPS);
            telemetry.addData("Target RPM",
                    TuningConfig.toRPM(pollenShooterTargetTPS));

            telemetry.addData("Actual TPS", pollen_shooter.getVelocity());

            telemetry.addData(
                    "Actual RPM",
                    toRPM(Math.abs(pollen_shooter.getVelocity()))
            );

            telemetry.addData(
                    "Distance to Blue Hive",
                    aprilTagWebcam.distance_to_raised_hive_blue()
            );

            telemetry.update();
        }
    }

    // Convert ticks per second to RPM
    public double toRPM(double tps) {
        return TuningConfig.toRPM(tps);
    }

    // Shooter PIDF control
    public void setShooterPID(double rpm) {

        double velocity = Math.abs(pollen_shooter.getVelocity());

        double currentRPM = toRPM(velocity);

        double power = shooterController.calculate(
                currentRPM,
                rpm
        );

        pollen_shooter.setPower(power);
    }

    // Reset IMU yaw
    void reset_yaw() {

        imu.resetYaw();

        telemetry.addLine("True North Initialized");
        telemetry.update();
    }
}
