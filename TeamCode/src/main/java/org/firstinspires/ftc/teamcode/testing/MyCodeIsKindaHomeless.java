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
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.testing;

import static java.lang.Math.abs;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.teleops.AprilTagWebcam;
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

@TeleOp(name="MyCodeIsKindaHomeless", group="Linear OpMode")
public class MyCodeIsKindaHomeless extends LinearOpMode {
     AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor shooter = null;
    private DcMotor intake = null;
    private CRServo indexer;

    private IMU imu;
    //private DcMotor frontLeft, frontRight;
    //private DcMotor backLeft, backRight;



    @Override
    public void runOpMode() {
        double max;
        aprilTagWebcam.init(hardwareMap, telemetry);


        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        indexer = hardwareMap.get(CRServo.class, "indexer");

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
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));
        imu.resetYaw();



        telemetry.addLine("True North Initialized");
        telemetry.update();


        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        int intake_state = 0;
        int intake_toggled = 0;
        double drive_speed_max = 1;


        waitForStart();
        runtime.reset();

        boolean lastStart = false;

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            aprilTagWebcam.update();
            AprilTagDetection id30 = aprilTagWebcam.getTagBySpecificID(30);
            aprilTagWebcam.displayDetectionTelemetry(id30);


            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;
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
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }
            if (gamepad1.right_trigger_pressed && intake_toggled == 0) {
                intake_toggled = 1;
                if (intake_state == 0) {
                    intake.setPower(0.7);

                    intake_state = 1;
                } else {
                    intake.setPower(0);

                    intake_state = 0;
                }

            } else if (!gamepad1.right_trigger_pressed) {
                intake_toggled = 0;
            }
            if (gamepad1.left_stick_button) {
                drive_speed_max = 0.25;
            } else {
                drive_speed_max = 1;
            }

            if (gamepad1.b) {
                indexer.setPower(-0.5);
                sleep(100);
                shooter.setPower(1);
                sleep(500);
                indexer.setPower(1);
                sleep(100);

            } else {
                shooter.setPower(0);
            }

            if (gamepad1.y) {
                if (aprilTagWebcam.distance_to_raised_hive_red() < 25) {
                    frontLeftPower = (-0.3);
                    backLeftPower = (-0.3);
                    frontRightPower = (-0.3);
                    backRightPower = (-0.3);

                } else if (aprilTagWebcam.distance_to_raised_hive_red() > 42.126) {
                    frontLeftPower = (0.3);
                    backLeftPower = (0.3);
                    frontRightPower = (0.3);
                    backRightPower = (0.3);

                } else {
                    frontLeftPower = (0);
                    backLeftPower = (0);
                    frontRightPower = (0);
                    backRightPower = (0);
                }

                if (gamepad1.left_trigger_pressed) {
                    if (aprilTagWebcam.apriltagangle(id30) < -5) {
                        frontLeftPower = (0.3);
                        backLeftPower = (0.3);
                        frontRightPower = (-0.3);
                        backRightPower = (-0.3);
                    } else if (aprilTagWebcam.apriltagangle(id30) > 5) {
                        frontLeftPower = (-0.3);
                        backLeftPower = (-0.3);
                        frontRightPower = (0.3);
                        backRightPower = (0.3);
                    } else {
                        frontLeftPower = (0);
                        backLeftPower = (0);
                        frontRightPower = (0);
                        backRightPower = (0);
                    }

                    if (gamepad1.y) {
                        telemetry.update();
                    }

                }


                // Send calculated power to wheels
                frontLeftDrive.setPower(frontLeftPower * drive_speed_max);
                frontRightDrive.setPower(frontRightPower * drive_speed_max);
                backLeftDrive.setPower(backLeftPower * drive_speed_max);
                backRightDrive.setPower(backRightPower * drive_speed_max);

                // Show the elapsed game time and wheel power.
                telemetry.addData("Status", "Run Time: " + runtime.toString());
                telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
                telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
                telemetry.addData("Current Max Speed", "%4.2f", drive_speed_max);

                InterpolatingTreeMap shooterTable = new InterpolatingTreeMap();
                shooterTable.put(15.0, 220.0);
                shooterTable.put(42.0, 410.0);
                shooterTable.put(30.0, 315.0);

                telemetry.addData("InterpolatedValue", "%4.2f", shooterTable.get(35.0) );
                telemetry.addData("InterpolatedValue", "%4.2f", shooterTable.get(10.0) );
                telemetry.addData("InterpolatedValue", "%4.2f", shooterTable.get(50.0) );

                telemetry.update();


            }
        }
    }
}