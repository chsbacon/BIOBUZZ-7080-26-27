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
//TODO change controller logic to when press Dpad in mode 1 to go to cardnal minus angle of robot
//TODO update all file pathing for accuracy

@TeleOp(name="TeleOpMain")
public class TeleOpMain extends LinearOpMode{
    private MecanumDrive drive;
    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {

        drive = new MecanumDrive(hardwareMap,new Pose2d(0, 0, 0));
        waitForStart();
        runtime.reset();

        double targetHeading = 0;
        boolean debounce = false;
        double intakePower = 0;
        double launchCoff = 0.65;
        boolean launchDebounce = false;
        boolean transferDebounce = false;
        double transferPower = 0.0;

        while(opModeIsActive()) {
            double pCoff = MecanumDrive.PARAMS.pCoff;
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double angle = Math.toDegrees(pose.heading.toDouble());

            if (DpadChecker()) {
                targetHeading = getDpadAngle();
            } else {
                targetHeading += gamepad1.right_stick_x;
            }

            double error = normalizeAngle(targetHeading - angle);
            double angularVelocity = error * pCoff;

            Vector2d input = new Vector2d(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x
            );

            // Field Ort Section
            double[] rTheta = new double[2];
            rTheta[0] = Math.sqrt((input.x * input.x) + (input.y * input.y));
            rTheta[1] = (Math.atan2(input.y, input.x)) - Math.toRadians(angle);
            Vector2d linearVelocity = new Vector2d(
                    rTheta[0] * Math.cos(rTheta[1]),
                    rTheta[0] * Math.sin(rTheta[1])
            );

            // Button actions code
            if (gamepad1.a && debounce) {
                debounce = false;
                intakePower = -0.55;
            }
            if (gamepad1.y && debounce) {
                debounce = false;
                intakePower = 0.55;
            }
            if (gamepad1.b && debounce) {
                intakePower = 0;
                debounce = false;
            }
            if (!gamepad1.y && !gamepad1.a && !gamepad1.b) {
                debounce = true;
            }
            if (gamepad2.left_bumper && launchDebounce && launchCoff > 0) {
                launchCoff -= 0.025;
                launchDebounce = false;
            }
            if (gamepad2.right_bumper && launchDebounce && launchCoff < 1) {
                launchCoff += 0.025;
                launchDebounce = false;
            }
            if (!gamepad2.left_bumper && !gamepad2.right_bumper) {
                launchDebounce = true;
            }
            if (gamepad2.a && transferDebounce) {
                transferPower = 0.45;
                transferDebounce = false;
            }
            if (gamepad2.y && transferDebounce) {
                transferPower = -.45;
                transferDebounce = false;
            }
            if(gamepad2.x && transferDebounce) {
                transferPower = -0.45/2;
                transferDebounce = false;
            }
            if (gamepad2.b && transferDebounce) {
                transferPower = 0;
                transferDebounce = false;
            }
            if(!gamepad2.a && !gamepad2.y && !gamepad2.b && !gamepad2.x) {
                transferDebounce = true;
            }

            double launchMax = 1860;
            // double launchTarget = launchMax * launchCoff;

            // double transferPower = gamepad2.right_stick_y * 0.3;
            // double launchPower = gamepad2.left_stick_y;

            drive.transferMotor.setPower(transferPower);

            // drive.launchMotor.setVelocity(launchTarget*gamepad2.left_stick_y);

            drive.launchMotor.setPower(gamepad2.right_stick_y*launchCoff);
            drive.intakeMotor.setPower(intakePower);

            drive.setDrivePowers(new PoseVelocity2d(linearVelocity, angularVelocity));

            telemetry.addData("x", pose.position.x);
            telemetry.addData("y", pose.position.y);
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
            telemetry.addData("error",error);
            telemetry.addData("targetHeading",targetHeading);
            telemetry.addData("targetHeading-angle",targetHeading-angle);
            telemetry.addData("transferPower",transferPower);
            telemetry.addData("intakePower",intakePower);
            telemetry.addData("launchPower",gamepad2.right_stick_y*launchCoff);
            telemetry.addData("launchTPS",drive.launchMotor.getVelocity());
            telemetry.addData("launch Multiplier", launchCoff);

            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            packet.fieldOverlay().setStroke("#3F51B5");
            Drawing.drawRobot(packet.fieldOverlay(), pose);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    // Normalizes angle to domain such that -180 < angle <= 180
    public double normalizeAngle(double angle) {
        while (angle > 180) {
            angle -= 360;
        }
        while (angle <= -180) {
            angle += 360;
        }
        return angle;
    }

    // Returns angle corresponding to Dpad button pressed
    public double getDpadAngle() {
        if(gamepad1.dpad_down) {
            return 180;
        } else if(gamepad1.dpad_right) {
            return -90;
        } else if(gamepad1.dpad_left) {
            return 90;
        } else {
            return 0;
        }
    }

    //returns true if the Dpad is checked
    public boolean DpadChecker (){
        if(gamepad1.dpad_down) {
            return true;
        } else if (gamepad1.dpad_up){
            return true;
        } else if (gamepad1.dpad_right) {
            return true;
        } else if (gamepad1.dpad_left){
            return true;
        } else{
            return false;
        }
    }
}
