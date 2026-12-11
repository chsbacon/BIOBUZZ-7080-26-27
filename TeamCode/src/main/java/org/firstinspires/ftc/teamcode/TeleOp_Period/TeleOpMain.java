package org.firstinspires.ftc.teamcode.TeleOp_Period;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.acmerobotics.roadrunner.ftc.PinpointIMU;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
@TeleOp(name="TeleOpMain")
public class TeleOpMain extends LinearOpMode{
    private MecanumDrive drive;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new MecanumDrive(hardwareMap,new Pose2d(0, 0, 0));
        int modeSwitch=0;
        boolean headingLock = false;
        boolean prevCircle = false;
        waitForStart();
        runtime.reset();
        double targetHeading = 0;
        double prevDpadAngle=0;
        boolean debounce = true;
        double intakePower=0;
        double launchPower = 0;
        double launchSlope=0.5;
        double transferPower = 0;
        boolean launchDebounce = false;
        boolean anotherVariable = false;
        while(opModeIsActive()) {
            double pCoff = MecanumDrive.PARAMS.pCoff;
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double angle = Math.toDegrees(pose.heading.toDouble());
            if (DpadChecker()) {
                headingLock = true;
                targetHeading = DpadAngle(angle);
                prevDpadAngle = targetHeading;
            }
            if (!headingLock) {
                targetHeading = prevDpadAngle;
            }
            if (gamepad1.circle && !prevCircle) {
                if (modeSwitch == 0) {
                    modeSwitch = 1;
                } else {
                    modeSwitch = 0;
                    targetHeading = angle;
                    prevDpadAngle = targetHeading;
                    headingLock = true;
                }
            }
            double error = normalizeAngle(targetHeading - angle);
            if (Math.abs(error) < 0.5) {//At the request of alston, this has been changed to 0.5 degrees
                headingLock = false;
            }
            double rotPower;
            prevCircle = gamepad1.circle;
            Vector2d input = new Vector2d(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x
            );
            //Takes inpute joystick commands and outpouts rotated verson to take into accoun the roentaion of the robot
            double[] rTheta = new double[2];
            rTheta[0] = Math.sqrt((input.x * input.x) + (input.y * input.y));
            rTheta[1] = (Math.atan2(input.y, input.x)) - Math.toRadians(angle);
            Vector2d rot = new Vector2d(
                    rTheta[0] * Math.cos(rTheta[1]),
                    rTheta[0] * Math.sin(rTheta[1])
            );
            if (gamepad1.a && debounce) {
                debounce = false;
                intakePower += 0.2;
            }
            if (gamepad1.y && debounce) {
                debounce = false;
                intakePower -= 0.2;
            }
            if (!gamepad1.y && !gamepad1.a) {
                debounce = true;
            }
            drive.intakeMotor.setPower(intakePower);
            if (!anotherVariable) {
                transferPower = 0.5*gamepad2.left_stick_y;
            } else if ((gamepad2.dpad_up || gamepad2.dpad_down) && !launchDebounce) {
                transferPower = (gamepad2.dpad_up) ? (0.75) : (-0.75);
                launchDebounce = true;
            }
            if (gamepad2.x && !launchDebounce) {
                anotherVariable = !anotherVariable;
                launchDebounce = true;
            }
            if (!anotherVariable && (gamepad2.dpad_up || gamepad2.dpad_down) && !launchDebounce){
                launchSlope += (gamepad2.dpad_up) ? (0.05) : (-0.05);
                launchDebounce = true;
            }

            if(!anotherVariable){
                launchPower=0.7*(gamepad2.right_stick_y);
            }else if ((gamepad2.right_bumper||gamepad2.left_bumper) && !launchDebounce){
                //TODO is negitive or positive the right type or rotation
                launchPower = (gamepad2.right_bumper) ? (launchPower + 0.05):(launchPower - 0.05);
                launchDebounce = true;
            }
            if (!gamepad2.left_bumper && !gamepad2.right_bumper && !gamepad2.x && !gamepad2.dpad_up && !gamepad2.dpad_down) {
                launchDebounce = false;
            }
            if(modeSwitch == 1){
                rotPower= -gamepad1.right_stick_x;
            }else {
                rotPower = error * pCoff;
            }
            //gives power to moters, either directly or using Vectors
            if(gamepad2.a)
                launchPower=0;
            if(gamepad2.b)
                transferPower=0;
            drive.launchMotor.setPower(launchPower);
            drive.transferMotor.setPower(transferPower);
            drive.setDrivePowers(new PoseVelocity2d(
                    rot,
                    rotPower
                ));

            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.addData("ortCard",anglesToCardnal(Math.toDegrees(pose.heading.toDouble())));
            telemetry.addData("error",error);
            telemetry.addData("mode",modeSwitch);
            telemetry.addData("targetHeading",targetHeading);
            telemetry.addData("targetHeading-angle",targetHeading-angle);
            telemetry.addData("launchVar",launchPower);
            telemetry.addData("LB", drive.leftBack.getPower());
            telemetry.addData("LF", drive.leftFront.getPower());
            telemetry.addData("RB", drive.rightBack.getPower());
            telemetry.addData("RF", drive.rightFront.getPower());
            telemetry.addData("LSlope",launchSlope);
            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), pose);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    //Takes gyroscope angle and returns closest cardinal angle
    public double anglesToCardnal(double angle){
        if(angle >= -45 && angle <= 45){
            return 0;
        } else if (angle >= -135 && angle <= 135){
            return 90*Math.signum(angle);
        } else {
            return 180;
        }
    }
    public double normalizeAngle(double angle) {

        while (angle >= 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }
    public double DpadAngle (double theOtherOption){
        if(gamepad1.dpad_down) {
            return 180;
        }else if(gamepad1.dpad_up){
            return 0;
        }else if(gamepad1.dpad_right) {
            return -90;
        }else if(gamepad1.dpad_left){
            return 90;
        } else {
            return theOtherOption;
        }
    }
    public boolean DpadChecker (){
        if(gamepad1.dpad_down) {
            return true;
        }else if(gamepad1.dpad_up){
            return true;
        }else if(gamepad1.dpad_right) {
            return true;
        }else if(gamepad1.dpad_left){
            return true;
        } else{
            return false;
        }
    }
}
