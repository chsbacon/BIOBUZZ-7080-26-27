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
@TeleOp(name="TeleOpTest")
public class TeleOpTest extends LinearOpMode{
    private MecanumDrive drive;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new MecanumDrive(hardwareMap,new Pose2d(0, 0, 0));
        waitForStart();
        runtime.reset();
        while(opModeIsActive()) {
            //test
            drive.transferMotor.setPower(-1);
            Pose2d pose = drive.localizer.getPose();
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
