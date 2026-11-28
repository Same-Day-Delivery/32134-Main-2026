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

            if (gamepad2.right_trigger<1) {
                if(DepblockerPosition>0) {
                    DepblockerPosition = DepblockerPosition - (gamepad2.right_trigger * blockSpeed);
                }
            }
            if (gamepad2.left_trigger<1) {
                if(DepblockerPosition<1) {
                    DepblockerPosition = blockerPosition + (gamepad2.left_trigger * blockSpeed);
                }
            }

            if (gamepad1.right_trigger<1) {
                if(blockerPosition>0) {
                    blockerPosition = blockerPosition - (gamepad1.right_trigger * blockSpeed);
                }
            }
            if (gamepad1.left_trigger<1) {
                if(blockerPosition<1) {
                    blockerPosition = blockerPosition + (gamepad1.left_trigger * blockSpeed);
                }
            }
            subSystem.blocker(blockerPosition);
            subSystem.Depblocker(DepblockerPosition);

            telemetry.addData("flywheel velocity", subSystem.getLauncherVelocity());
            telemetry.addData("Dep", DepblockerPosition);
            telemetry.addData("blocker", blockerPosition);
            telemetry.update();
            drive.update();

        }

    }
}

