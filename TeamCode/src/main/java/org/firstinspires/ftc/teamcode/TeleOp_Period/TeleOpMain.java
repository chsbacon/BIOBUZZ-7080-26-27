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
        double transferPower = 0;
        boolean launchDebounce = false;
        boolean transferDebounce =false;
        double angleVelocity;
        double pCoff = MecanumDrive.PARAMS.pCoff;
        while(opModeIsActive()) {
            /*
            ~~~~~Heading Logic
            */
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
            /*
            ~~~~~ Switch between manule and dpad modes logic
            */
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
            if (Math.abs(error) < 0.5) {
                headingLock = false;
            }
            prevCircle = gamepad1.circle;
            /*
            ~~~~~~Rotating for field ort
            */
            Vector2d input = new Vector2d(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x
            );
            double[] rTheta = new double[2];
            rTheta[0] = Math.sqrt((input.x * input.x) + (input.y * input.y));
            rTheta[1] = (Math.atan2(input.y, input.x)) - Math.toRadians(angle);
            Vector2d rotatedJoystickInput = new Vector2d(
                    rTheta[0] * Math.cos(rTheta[1]),
                    rTheta[0] * Math.sin(rTheta[1])
            );
            /*
            ~~~~~Intake Logic
            */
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
            /*
            ~~~~~Transfer Logic
            */
            if ((gamepad2.dpad_up || gamepad2.dpad_down) && !transferDebounce) {
                transferPower += (gamepad2.dpad_up) ? (0.1) : (-0.1);
                transferDebounce = true;
            }
            drive.transferMotor.setPower(transferPower);
            /*
            ~~~~~Launch Logic
            */
            //during testing yesterday 0.8 was for yellow and 0.9 was for red/blue, so I have that mapped to left and right bumper
            if((gamepad2.right_bumper||gamepad2.left_bumper) && !launchDebounce){
                launchPower = (gamepad2.right_bumper) ? (0.8) : (0.9);
                launchDebounce = true;
            }else{
                if ((gamepad2.dpad_right || gamepad2.dpad_left) && !launchDebounce) {
                    launchPower += (gamepad2.dpad_right) ? (0.05) : (-0.05);
                    launchDebounce = true;
                }
            }
            drive.launchMotor.setPower(launchPower);
            /*
            ~~~~~Final Driving Logic Logic
            */
            if(modeSwitch == 1){
                angleVelocity= -gamepad1.right_stick_x;
            }else {
                //TODO Change pCoff if robot PID is not working
                angleVelocity = error * pCoff;
            }
            //For PoseVel2d input one is x and y vel as vector, and input two is angular valocity
            drive.setDrivePowers(new PoseVelocity2d(
                    rotatedJoystickInput,
                    angleVelocity
                ));
            /*
            ~~~~~Misc Logic + telementry
            */
            if (!gamepad2.left_bumper && !gamepad2.right_bumper && !gamepad2.dpad_right && !gamepad2.dpad_left) {
                launchDebounce = false;
            }
            if(!gamepad2.dpad_up && !gamepad2.dpad_down){
                transferDebounce=false;
            }
            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.addData("targetHeading",targetHeading);
            telemetry.addData("targetHeading-angle",targetHeading-angle);
            telemetry.addData("launchPower",launchPower);
            telemetry.addData("TransferPower",transferPower);
            telemetry.addData("LB Power", drive.leftBack.getPower());
            telemetry.addData("LF Power", drive.leftFront.getPower());
            telemetry.addData("RB Power", drive.rightBack.getPower());
            telemetry.addData("RF Power", drive.rightFront.getPower());
            telemetry.update();
            TelemetryPacket packet = new TelemetryPacket();
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), pose);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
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
