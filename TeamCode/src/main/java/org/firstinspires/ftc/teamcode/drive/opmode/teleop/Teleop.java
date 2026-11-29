package org.firstinspires.ftc.teamcode.drive.opmode.teleop;

// Imported Libraries

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.drive.SubSystem;

// Other Libraries


// Global Variables


// Devices


@TeleOp(group = "drive")
public class Teleop extends LinearOpMode {

    double blockerPosition = 0.5;
    double DepblockerPosition = 0.5;
    double blockSpeed = 0.1;
    double movePower = 1;

    @Override
    public void runOpMode() throws InterruptedException {
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);         // Change to SampleTankDrive if using tank drive
        drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        SubSystem subSystem = new SubSystem();
        subSystem.init(hardwareMap, drive);


        waitForStart();

        while (!isStopRequested()) {
            // drive

            if(gamepad1.dpad_up){
                movePower = 0.3;
            } else {
                movePower = 1;
            }
            subSystem.driveWithLockOn(
                    -gamepad1.left_stick_y*movePower,
                    -gamepad1.left_stick_x*movePower,
                    -gamepad1.right_stick_x*movePower
            );

            // bind handlers

            subSystem.handleIntake(gamepad1.a, gamepad1.y);
            subSystem.handleLauncher(gamepad1.left_bumper);
            subSystem.handlePass(gamepad1.right_bumper);
            subSystem.handleDepolinator(gamepad1.start);

            if (gamepad2.right_trigger<1) {
                if(blockerPosition>0.4) {
                    blockerPosition = blockerPosition - (gamepad2.right_trigger * blockSpeed);
                }
            }
            if (gamepad2.left_trigger<1) {
                if(blockerPosition<1) {
                    blockerPosition = blockerPosition + (gamepad2.left_trigger * blockSpeed);
                }
            }

            subSystem.blocker(blockerPosition);




            telemetry.addData("flywheel velocity", subSystem.getLauncherVelocity());
            telemetry.addData("inputs", gamepad1.toString());
            telemetry.addData("inputs", gamepad2.toString());
            telemetry.update();
            drive.update();

        }

    }
}

