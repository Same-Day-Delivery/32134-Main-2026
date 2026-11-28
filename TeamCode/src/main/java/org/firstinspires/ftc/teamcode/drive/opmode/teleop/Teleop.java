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

    @Override
    public void runOpMode() throws InterruptedException {
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);         // Change to SampleTankDrive if using tank drive
        drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        SubSystem subSystem = new SubSystem();
        subSystem.init(hardwareMap, drive);


        waitForStart();

        while (!isStopRequested()) {
            // drive
            subSystem.handleLockOn(gamepad1.right_bumper);

            subSystem.driveWithLockOn(
                    -gamepad1.left_stick_y,   // forward
                    -gamepad1.left_stick_x,   // strafe (left is +)
                    -gamepad1.right_stick_x   // manual turn (CCW is +)
            );

            // bind handlers

            subSystem.handleIntake(gamepad1.b, gamepad1.y);
            subSystem.handleLauncher(gamepad1.x);
            subSystem.handlePass(gamepad1.a);
            subSystem.handleDepolinator(gamepad1.start);

            if (gamepad1.dpadDownWasPressed()){
                subSystem.blocker(0.0);
            }
            if (gamepad1.dpadUpWasPressed()){
                subSystem.blocker(0.25);
            }
            if (gamepad1.dpadRightWasPressed()){
                subSystem.blocker(0.5);
            }
            if (gamepad1.dpadLeftWasPressed()){
                subSystem.blocker(0.75);
            }
            if (gamepad2.dpadDownWasPressed()){
                subSystem.Depblocker(0.0);
            }
            if (gamepad2.dpadUpWasPressed()){
                subSystem.Depblocker(0.25);
            }
            if (gamepad2.dpadRightWasPressed()){
                subSystem.Depblocker(0.5);
            }
            if (gamepad2.dpadLeftWasPressed()){
                subSystem.Depblocker(0.75);
            }

            telemetry.addData("flywheel velocity", subSystem.getLauncherVelocity());
            telemetry.addData("inputs", gamepad1.toString());
            telemetry.addData("inputs", gamepad2.toString());
            telemetry.update();
            drive.update();

        }

    }
}

