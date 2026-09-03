package org.firstinspires.ftc.teamcode.drive.opmode.teleop;

// Roadrunner Libraries
import org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.drive.StandardTrackingWheelLocalizer;
import org.firstinspires.ftc.teamcode.drive.DriveConstants;

// Other Libraries
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.gamepad.Gamepad;




// Global Variables



// Devices

private DcMotor motor1;



@TeleOp(group = "drive")
public class SampleTeleop extends OpMode {


    // Device Mapping
    motor1 = hardwareMap.get(DcMotor.class, "motor");






    @Override
    public void runOpMode() throws InterruptedException {
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);         // Change to SampleTankDrive if using tank drive
        drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        while (!isStopRequested()) {
            drive.setWeightedDrivePower(
                    new Pose2d(
                            -gamepad1.left_stick_y,
                            -gamepad1.left_stick_x,
                            -gamepad1.right_stick_x
                    )
            );

            drive.update();

            if (gamepad2.left_trigger > 0.5) {
                motor1.setPower(gamepad1.left_trigger);
            } else {
                motor1.setPower(0.01);
            }




        }
    }
}

