package org.firstinspires.ftc.teamcode.Auto_Period;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@Autonomous(name="flowerLaunch")
public class flowerIntakeLaunch extends LinearOpMode {
    double launchP = 0.6;
    double launchRest = 0.2;
    double intakeP = -0.6;
    double transferP = 0.6;
    public void runOpMode () throws InterruptedException{

        Pose2d beginPose = new Pose2d(61, -12, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        waitForStart();
        Actions.runBlocking(
                drive.actionBuilder(beginPose)
                        .strafeTo(new Vector2d(58,-12))
                        .build()
        );
        drive.launchMotor.setPower(launchP);

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(58,-12, Math.toRadians(-180)))
                        .waitSeconds(2.5)
                        .build()
        );

        drive.transferMotor.setPower(transferP);
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(60,-12, Math.toRadians(-180)))
                        .waitSeconds(4.5)
                        .build()
        );
        drive.launchMotor.setPower(launchRest);
        drive.transferMotor.setPower(0);
        drive.intakeMotor.setPower(intakeP);
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(60,-12, Math.toRadians(-180)))
                        .setTangent(-90)
                        .splineToLinearHeading(new Pose2d(24,-52, Math.toRadians(-90)), Math.toRadians(-90))
                        .build()
        );
        //engage flower servo thing???? idfk what we stop here to do

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(24,-52, Math.toRadians(-90)))
                        .waitSeconds(2)
                        .lineToY(-58)
                        .waitSeconds(3)
                        .setTangent(Math.toRadians(90))
                        .splineToLinearHeading(new Pose2d(60,-13, Math.toRadians(180)), Math.toRadians(90))
                        .build()
        );
        drive.launchMotor.setPower(launchP);
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(60,-13, Math.toRadians(180)))
                        .waitSeconds(2)
                        .build()
        );
        drive.transferMotor.setPower(transferP);
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(60,-13, Math.toRadians(180)))
                        .waitSeconds(4.5)
                        .build()
        );
        drive.launchMotor.setVelocity(0);
        drive.transferMotor.setPower(0);
        drive.intakeMotor.setPower(0);
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(60,-13, Math.toRadians(180)))
                        .setTangent(-90)
                        .splineToLinearHeading(new Pose2d(-45,-60, Math.toRadians(90)), Math.toRadians(180))
                        .build()
        );
    }
}