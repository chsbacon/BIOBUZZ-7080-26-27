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
@Autonomous(name="launchAuto")
public class launchAuto extends LinearOpMode {
    public void runOpMode() throws InterruptedException {

        Pose2d beginPose = new Pose2d(61, -12, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);
        DcMotorEx launchMotor = hardwareMap.get(DcMotorEx.class, "launchMotor");
        DcMotorEx transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        waitForStart();
        Actions.runBlocking(
                drive.actionBuilder(beginPose)
                        .strafeTo(new Vector2d(58,-12))
                        .build()
        );
        launchMotor.setVelocity(1075);
        double launchStartTime = getRuntime();
                Actions.runBlocking(
                         drive.actionBuilder(new Pose2d(58,-12, Math.toRadians(-180)))
                                 .waitSeconds(2.5)
                                 .build()
        );
        transferMotor.setPower(.6);
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(58,-12, Math.toRadians(-180)))
                        .waitSeconds(4.5)
                        .build()
        );
        launchMotor.setPower(0);
        transferMotor.setPower(0);
                Actions.runBlocking(
                        drive.actionBuilder(new Pose2d(58, -12, Math.toRadians(180)))
                                .setTangent(Math.toRadians(-90))
                                .splineToSplineHeading(new Pose2d(0, -45, Math.toRadians(90)), Math.toRadians(180))
                                .setTangent(Math.toRadians(180))
                                .splineToConstantHeading(new Vector2d(-24, -60), Math.toRadians(180))
                                .build()
                );
            }
        }
