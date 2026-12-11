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
import org.firstinspires.ftc.teamcode.messages.DriveCommandMessage;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
//TODO change controller logic to when press Dpad in mode 1 to go to cardnal minus angle of robot
//TODO update all file pathing for accuracy
//This is just a test comment u can delete this if u see it
@TeleOp(name="TeleOpMain")
public class TeleOpMain extends LinearOpMode{
    private MecanumDrive drive;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new MecanumDrive(hardwareMap,new Pose2d(0, 0, 0));
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        DcMotorEx launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        double transferPower = 0.0;
        int modeSwitch=0;
        boolean headingLock = false;
        boolean prevCircle = false;
        waitForStart();
        runtime.reset();
        double targetHeading = 0;
        double prevDpadAngle=0;
        boolean debounce = true;
        double intakePower=0;
        while(opModeIsActive()) {
            launchMotor.setPower(gamepad2.right_stick_y);
            transferMotor.setPower(transferPower);
            double pCoff = MecanumDrive.PARAMS.pCoff;
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double angle = Math.toDegrees(pose.heading.toDouble());
            if(gamepad2.b){transferPower = 0;}

            if(gamepad2.y && debounce && transferPower < 1) {
                transferPower += 0.1;
                debounce = false;
            }
            if(gamepad2.a && debounce && transferPower > 0) {
                transferPower -= 0.1;
                debounce = false;
            }

            if(DpadChecker()) {
                headingLock = true;
                targetHeading = DpadAngle(anglesToCardnal(angle));
                prevDpadAngle = targetHeading;
            }
            if (!headingLock) {
                targetHeading = prevDpadAngle;
            }
            if(gamepad1.circle && !prevCircle) {
                if(modeSwitch==0) {
                    modeSwitch=1;
                } else {
                    modeSwitch = 0;
                    targetHeading = anglesToCardnal(angle);
                    prevDpadAngle = targetHeading;
                    headingLock = true;
                }
            }

            double error= normalizeAngle(targetHeading - angle);

            if(Math.abs(error) < 0.5) {//At the request of alston, this has been changed to 0.5 degrees
                headingLock = false;
            }
            double rotPower;
            prevCircle = gamepad1.circle;
            Vector2d input = new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x);
            //Takes inpute joystick commands and outpouts rotated verson to take into accoun the roentaion of the robot
            double[] rTheta = new double[2];
            rTheta[0]=Math.sqrt((input.x*input.x)+(input.y*input.y));
            rTheta[1]=(Math.atan2(input.y,input.x))-Math.toRadians(angle);
            Vector2d rot = new Vector2d(
                    rTheta[0]*Math.cos(rTheta[1]),
                    rTheta[0]*Math.sin(rTheta[1])
            );
            if(gamepad1.a && debounce){
                debounce = false;
                intakePower +=0.2;
            }
            if (gamepad1.y && debounce){
                debounce = false;
                intakePower-=0.2;
            }
            if(!gamepad1.y && !gamepad1.a && !gamepad2.y && !gamepad2.a){
                debounce = true;
            }
            drive.intakeMotor.setPower(intakePower);
            if(modeSwitch == 1){
                /*targetHeading = Math.toDegrees(Math.atan2(rotInput.y,rotInput.x)-Math.toRadians(angle));
                error= normalizeAngle(targetHeading - angle);
                */
                rotPower= -gamepad1.right_stick_x;
            }else {
                rotPower = error * pCoff;
            }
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
            telemetry.addData("transferPower",transferPower);
            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), pose);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }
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
