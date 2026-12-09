/* Copyright (c) 2021 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITEDsdwdw
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static java.lang.Math.abs;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

/*
 * This file contains an example of a Linear "OpMode".
 * An OpMode is a 'program' that runs in either the autonomous or the teleop period of an FTC match.
 * The names of OpModes appear on the menu of the FTC Driver Station.
 * When a selection is made from the menu, the corresponding OpMode is executed.
 *
 * This particular OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
 * This code will work with either a Mecanum-Drive or an X-Drive train.
 * Both of these drives are illustrated at https://gm0.org/en/latest/docs/robot-design/drivetrains/holonomic.html
 * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
 *
 * Also note that it is critical to set the correct rotation direction for each motor.  See details below.
 *
 * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
 * Each motion axis is controlled by one Joystick axis.
 *
 * 1) Axial:    Driving forward and backward               Left-joystick Forward/Backward
 * 2) Lateral:  Strafing right and left                     Left-joystick Right and Left
 * 3) Yaw:      Rotating Clockwise and counterclockwise    Right-joystick Right and Left
 *
 * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
 * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
 * the direction of all 4 motors (see code below).
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */
@Configurable
@TeleOp(name="TrueNorthDriverPracticeNoShoot", group="Linear OpMode")
public class TrueNorthDriverPracticeNoShoot extends LinearOpMode {
    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    //private DcMotorEx pollen_shooter = null;
    //private DcMotorEx nectar_shooter = null;
    private DcMotor intake = null;
    //private DcMotor indexer = null;
    private Servo left_servo = null;
    private Servo right_servo = null;
    //public static double pollenShooterTargetTPS = 1375;
    //public static double nectarShooterTargetTPS = 1400;
    public static double leftservopos = 0.2;
    public static double rightservopos = 0.8;

    private IMU imu;
    //private DcMotor frontLeft, frontRight;
    //private DcMotor backLeft, backRight;

    //Shooting commands
    ElapsedTime flywheelTimer = new ElapsedTime();
    ElapsedTime indexerTimer = new ElapsedTime();

    /*public Command readyFlywheel(double idealPower) {
        return Command.build()
                .setStart(() -> {
                    flywheelTimer.reset();
                })
                .setDone(()-> flywheelTimer.milliseconds() >= 250)
                .setEnd(endCondition-> {
                    pollen_shooter.setVelocity(idealPower);
                });}

    double idealPower = 0;

    public Command runIndexer() {
        return Command.build()
                .setStart(() -> {
                    indexerTimer.reset();})
                .setExecute(() -> {
                    indexer.setPower(1);})
                .setDone(() ->  indexerTimer.milliseconds() >= 1000)
                .setEnd(endCondition-> indexer.setPower(-1));
    }
    Command shoot(double ShootingPower) {
        return parallel(
                runIndexer(),
                readyFlywheel(ShootingPower)
        );
    }
*/

    @Override
    public void runOpMode() {
        double max;
        aprilTagWebcam.init(hardwareMap, telemetry);
        Scheduler.reset();


        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        //pollen_shooter = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
        //indexer = hardwareMap.get(DcMotor.class, "indexer");
        //nectar_shooter = hardwareMap.get(DcMotorEx.class, "nectar_shooter");
        right_servo = hardwareMap.get(Servo.class, "right_servo");
        left_servo = hardwareMap.get(Servo.class, "left_servo");

        // ########################################################################################
        // !!!            IMPORTANT Drive Information. Test your motor directions.            !!!!!
        // ########################################################################################
        // Most robots need the motors on one side to be reversed to drive forward.
        // The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
        // that your motors are turning in the correct direction.  So, start out with the reversals here, BUT
        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        //pollen_shooter.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        //nectar_shooter.setDirection(DcMotor.Direction.REVERSE);
        //pollen_shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //pollen_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //pollen_shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //nectar_shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //nectar_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));
        reset_yaw();


        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        int intake_state = 0;
        int intake_toggled = 0;
        double drive_speed_max = 1;


        waitForStart();
        runtime.reset();

        //Table of working shooting distances and rpm pairs, not accurate, needs testing
        InterpolatingTreeMap shooterTable = new InterpolatingTreeMap();
        shooterTable.put(15.0, 500.0);
        shooterTable.put(42.0, 500.0);
        shooterTable.put(30.0, 500.0);

        //schedule(shoot(shooterTable.get(aprilTagWebcam.distance_to_raised_hive_red())));
        boolean lastStart = false;
        boolean shooterOn = false;
        boolean shooting = false;


        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            aprilTagWebcam.update();
            AprilTagDetection id30 = aprilTagWebcam.getTagBySpecificID(30);
            aprilTagWebcam.displayDetectionTelemetry(id30);


            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;
            double rx = gamepad1.right_stick_x;
            if (gamepad1.start && !lastStart) {
                imu.resetYaw();
            }
            lastStart = gamepad1.start;
            // Get heading in radians
            double heading = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.RADIANS);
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
            // Set motor powers
            frontLeftDrive.setPower(frontLeftPower);
            backLeftDrive.setPower(backLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backRightDrive.setPower(backRightPower);
            //Telemetry
            telemetry.addData("Heading (Degrees)",
                    Math.toDegrees(heading));
            telemetry.addData("Forward", rotY);
            telemetry.addData("Strafe", rotX);
            telemetry.update();

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(abs(frontLeftPower), abs(frontRightPower));
            max = Math.max(max, abs(backLeftPower));
            max = Math.max(max, abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }
            if(gamepad1.right_trigger_pressed&&intake_toggled==0){
                intake_toggled = 1;
                if(intake_state == 0){
                        intake.setPower(1);

                        intake_state = 1;
                    }else{
                        intake.setPower(0);

                        intake_state = 0;
                }

            }else if(!gamepad1.right_trigger_pressed){
                intake_toggled = 0;
            }
            if(gamepad1.right_bumper) {
                intake.setPower(-1);
            }
            if (gamepad1.left_stick_button){
                drive_speed_max = 0.25;
            } else {
                drive_speed_max = 1;
            }

            /*if(gamepad1.a){
                indexer.setPower(0.4);
            }
            else{
                indexer.setPower(-0.5);
            }*/
            /*shooting code?
            if (gamepad1.b&&shooting == false){
                shooting = true;
                if (!shooterOn) {
                    Scheduler.execute();
                    shooterOn = true;
                }
                else {
                    shooterOn = false;
                }
            }else if (gamepad1.b){
                shooting = false;
                pollen_shooter.setPower(0);
                Scheduler.reset();
                schedule(shoot(shooterTable.get(aprilTagWebcam.distance_to_raised_hive_red())));
            }


            else{
                pollen_shooter.setVelocity(-0);
                nectar_shooter.setVelocity(0);
            }
            */

            if(gamepad1.dpadUpWasPressed()){
                reset_yaw();
                telemetry.update();
            }
            //CHECK THIS!!!!!!!!!!!!!!!!!
            /*if(gamepad1.dpad_right){
                indexer.setPower(0.8);
            }
            else{
                indexer.setPower(-0.5);
            }
             */
            if(gamepad1.left_bumper){
                left_servo.setPosition(leftservopos);
                right_servo.setPosition(rightservopos);

            }
            else{
                left_servo.setPosition(1);
                right_servo.setPosition(0);
            }



            if(gamepad1.left_trigger_pressed){
                if(aprilTagWebcam.apriltagangle(id30) < -5){
                    frontLeftPower = (0.3);
                    backLeftPower = (0.3);
                    frontRightPower = (-0.3);
                    backRightPower = (-0.3);
                }
                else if(aprilTagWebcam.apriltagangle(id30) > 5 ){
                    frontLeftPower = (-0.3);
                    backLeftPower = (-0.3);
                    frontRightPower = (0.3);
                    backRightPower = (0.3);
                }
                else {
                    frontLeftPower = (0);
                    backLeftPower = (0);
                    frontRightPower = (0);
                    backRightPower = (0);
                }

            }


            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower*drive_speed_max);
            frontRightDrive.setPower(frontRightPower*drive_speed_max);
            backLeftDrive.setPower(backLeftPower*drive_speed_max);
            backRightDrive.setPower(backRightPower*drive_speed_max);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Current Max Speed", "%4.2f", drive_speed_max);
            //telemetry.addData("Target TPS", pollenShooterTargetTPS);
            //telemetry.addData("Actual TPS", pollen_shooter.getVelocity());
            telemetry.addData("Distance to Blue Hive", aprilTagWebcam.distance_to_raised_hive_blue());
            telemetry.update();
        }
    }
    void reset_yaw(){
        imu.resetYaw();

        telemetry.addLine("True North Initialized");
        telemetry.update();
    }
}