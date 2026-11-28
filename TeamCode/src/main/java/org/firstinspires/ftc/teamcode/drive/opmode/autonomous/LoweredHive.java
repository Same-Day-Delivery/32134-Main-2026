package org.firstinspires.ftc.teamcode.drive.opmode.autonomous;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.drive.SubSystem;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

@Autonomous(name = "Lowered Hive", group = "drive")
public class LoweredHive extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
        SubSystem subSystem = new SubSystem();
        subSystem.init(hardwareMap, drive);

        drive.setPoseEstimate(new Pose2d(-70, 0, Math.toRadians(0)));

        subSystem.storeDepolinator();

        TrajectorySequence auto = drive.trajectorySequenceBuilder(new Pose2d(-70, 15, Math.toRadians(0)))
                .addTemporalMarker(0.0, subSystem::startLauncher)

                .waitSeconds(10)

                // shoot
                .addTemporalMarker(subSystem::startLauncher)
                .addTemporalMarker(subSystem::startIntake)

                // 1
                .waitSeconds(3)
                .addTemporalMarker(subSystem::startPass)
                .waitSeconds(5)
                .addTemporalMarker(subSystem::stopPass)

                .lineTo(new Vector2d(-50, 55))
                .turn(Math.toRadians(270))
                .lineTo(new Vector2d(28, 69))

                // park
                //.lineToLinearHeading(PARK_POSE)
                .build();

        telemetry.addLine("ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        drive.followTrajectorySequenceAsync(auto);

        while (opModeIsActive() && !isStopRequested() && drive.isBusy()) {
            drive.update();

            Pose2d p = drive.getPoseEstimate();
            telemetry.addData("x", p.getX());
            telemetry.addData("y", p.getY());
            telemetry.addData("heading", Math.toDegrees(p.getHeading()));
            telemetry.update();
        }

        subSystem.stopPass();
        subSystem.stopIntake();
        subSystem.stopLauncher();
    }
}