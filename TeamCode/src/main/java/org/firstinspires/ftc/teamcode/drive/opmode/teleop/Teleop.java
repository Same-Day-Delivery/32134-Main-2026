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

    @Override
    public void runOpMode() throws InterruptedException {
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);         // Change to SampleTankDrive if using tank drive
        drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        SubSystem subSystem = new SubSystem();
        subSystem.init(hardwareMap, drive);

        subSystem.storeDepolinator();

        waitForStart();

        while (!isStopRequested()) {
            // drive
            drive.setWeightedDrivePower(
                    new Pose2d(
                            -gamepad1.left_stick_y,
                            -gamepad1.left_stick_x,
                            -gamepad1.right_stick_x
                    )
            );

            drive.update();

            // bind handlers

            subSystem.handleIntake(gamepad1.right_bumper, gamepad1.left_bumper);
            subSystem.handleLauncher(gamepad1.a);
            subSystem.handlePass(gamepad1.x);
            subSystem.handleDepolinator(gamepad1.b);

        }


    }
}

