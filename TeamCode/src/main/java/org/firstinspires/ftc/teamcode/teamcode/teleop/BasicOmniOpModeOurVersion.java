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

package org.firstinspires.ftc.teamcode.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorEx;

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
 * 3) Yaw:      Rotating Clockwise and counter clockwise    Right-joystick Right and Left
 *
 * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
 * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
 * the direction of all 4 motors (see code below).
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@TeleOp(name="Basic: Omni Linear OpMode 2 Two 2 Controller", group="Linear OpMode")
//@Disabled
public class BasicOmniOpModeOurVersion extends LinearOpMode {

    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intakeMotor = null;
    private DcMotor flipperMotor = null;
    private DcMotor launchMotor = null;
    //private DcMotorEx leftPod = null;
    //private DcMotorEx rightPod = null;
    //private DcMotorEx perpPod = null;

    @Override
    public void runOpMode() {


        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        flipperMotor = hardwareMap.get(DcMotor.class, "flipper");
        launchMotor = hardwareMap.get(DcMotor.class, "launcher");

        //leftPod = hardwareMap.get(DcMotorEx.class, "leftPod");
        //rightPod = hardwareMap.get(DcMotorEx.class, "rightPod");
        //perpPod = hardwareMap.get(DcMotorEx.class, "perpPod");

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
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeftDrive. setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftDrive. setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        double max_speed = 0.8;

        //Odometry variables



        double x_pos = 0;
        double y_pos = 0;

        double prev_left_encoder_pos = 0;
        double prev_right_encoder_pos = 0;
        double prev_center_encoder_pos = 0;
        double heading = 0;

        final double inchesPerTick = 0.002968435 * (17.0 / 12.0) * (8.0 / 10.91666);//some value please calculate!!
        final double rotationCalibration = 43.2364933897 / 30 * (30 /22.655) / (30 / 16.25);
        double trackwidth = 14.375;
        double forward_offset = -4.98; //<- please change it is wrong right now? 8.05 to 8.25 to -8.25 then reversed

        double shakePower = 0.9;

        boolean globalControl = false; // Starting state

        double launchMotorPower = 0;

        double tempAxial = 0;
        double tempLateral = 0;



        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            if(globalControl) {
                tempAxial = axial;
                tempLateral = lateral;

                lateral = (tempLateral * Math.cos(heading)) - (tempAxial * Math.sin(heading));
                axial = (tempLateral * Math.sin(heading)) + (tempAxial * Math.cos(heading));
            }

            double shakeyCoeff = gamepad2.dpad_up ? 4 * Math.PI : 0.0;

            axial += Math.signum(Math.sin(shakeyCoeff * runtime.seconds())) * shakePower;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;
            double intakePower = 0;
            double servoMotorsPower = 0;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            // Odometry code

            //defines the variables

            double left_encoder_pos = -frontLeftDrive.getCurrentPosition() * inchesPerTick;
            double right_encoder_pos = -  backLeftDrive.getCurrentPosition() * inchesPerTick;
            double center_encoder_pos = frontRightDrive.getCurrentPosition() * inchesPerTick;

            // Place holders

            // This is the function, it will eventually just be called here and actually defined in another file
            double delta_left_encoder_pos = left_encoder_pos - prev_left_encoder_pos;
            double delta_right_encoder_pos = right_encoder_pos - prev_right_encoder_pos;
            double delta_center_encoder_pos = center_encoder_pos - prev_center_encoder_pos;

            double phi = ((delta_left_encoder_pos - delta_right_encoder_pos) / trackwidth) / rotationCalibration;
            double delta_middle_pos = (delta_left_encoder_pos + delta_right_encoder_pos) / 2;
            double delta_perp_pos = delta_center_encoder_pos - forward_offset * phi;
            double delta_x = (delta_perp_pos * Math.cos(heading) - delta_middle_pos * Math.sin(heading));
            double delta_y = delta_perp_pos * Math.sin(heading) + delta_middle_pos * Math.cos(heading);

            x_pos += delta_x;
            y_pos += delta_y;
            heading += phi;

            prev_left_encoder_pos = left_encoder_pos;
            prev_right_encoder_pos = right_encoder_pos;
            prev_center_encoder_pos = center_encoder_pos;




            // This is test code:
            //
            // Uncomment the following code to test your motor directions.
            // Each button should make the corresponding motor run FORWARD.
            //   1) First get all the motors to take to correct positions on the robot
            //      by adjusting your Robot Configuration if necessary.
            //   2) Then make sure they run in the correct direction by modifying the
            //      the setDirection() calls above.
            // Once the correct motors move in the correct direction re-comment this code.

            /*
            frontLeftPower  = gamepad1.x ? 1.0 : 0.0;  // X gamepad
            backLeftPower   = gamepad1.a ? 1.0 : 0.0;  // A gamepad
            frontRightPower = gamepad1.y ? 1.0 : 0.0;  // Y gamepad
            backRightPower  = gamepad1.b ? 1.0 : 0.0;  // B gamepad
            */
            if (gamepad2.right_bumper) {
                intakePower = 1;
            } else if (gamepad2.right_trigger_pressed) {
                intakePower = -1;
            } else {
                intakePower = 0.0;
            }

            if (gamepad2.left_bumper){ // same as intake right now
                servoMotorsPower = 0.5;
            } else if (gamepad2.left_trigger_pressed) {
                servoMotorsPower = -0.5;
            } else {
                servoMotorsPower = 0;
            }

            if (gamepad2.x) {
                launchMotorPower = -0.53;
            }

            if (gamepad2.y) {
                launchMotorPower = 0;
            }

            if (gamepad1.left_bumper){
                max_speed = 0.3;
                //launchMotorPower = 0.5; // not now, sillies
            } else {
                max_speed = 0.8;
                //launchMotorPower = 0; // not now sillies
            }

            if (gamepad1.dpadDownWasPressed()) {
                globalControl = !globalControl;
            }



            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower * max_speed);
            frontRightDrive.setPower(frontRightPower * max_speed);
            backLeftDrive.setPower(backLeftPower * max_speed);
            backRightDrive.setPower(backRightPower * max_speed);
            intakeMotor.setPower(intakePower);
            flipperMotor.setPower(servoMotorsPower);
            launchMotor.setPower(launchMotorPower);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Intake: ", intakePower);
            telemetry.addData("X position:", x_pos);
            telemetry.addData("Y position:", y_pos);
            telemetry.addData("Heading direction revolutions:" + String.valueOf(Math.floor(heading / (2 * Math.PI))) + "Degrees:", Math.toDegrees(heading % (2 * Math.PI)));
            telemetry.addData("Left Encoder", frontLeftDrive.getCurrentPosition());
            telemetry.addData("Right Encoder", backLeftDrive.getCurrentPosition());
            telemetry.addData("Perp Encoder", frontRightDrive.getCurrentPosition());
            telemetry.addData("delta perp pos", delta_perp_pos);

            telemetry.update();


        }
    }

}
