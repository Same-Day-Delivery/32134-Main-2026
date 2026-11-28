package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.drive.Drive;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;


@Config
public class SubSystem {

    // ---------------------------------------------------------------
    // HuskyLens / AprilTag following tuning (shows up in FTC Dashboard
    // since this class is @Config).
    // ---------------------------------------------------------------

    // HuskyLens reports block centers in a 320x240 image.
    public static int HUSKYLENS_FRAME_WIDTH = 320;

    // Proportional gain converting pixel error -> turn power.
    // Flip the sign if the robot turns away from the tag instead of towards it.
    public static double APRILTAG_TURN_GAIN = 0.006;

    // Cap on how hard the robot is allowed to spin while following a tag.
    public static double APRILTAG_MAX_TURN_POWER = 0.4;

    // Pixel error smaller than this is treated as "centered" (prevents jitter).
    public static int APRILTAG_TURN_DEADBAND = 4;

    // Works with any Road Runner drive (SampleMecanumDrive, SampleTankDrive, ...).
    private Drive drive;

    private HuskyLens huskyLens;

    // Motors Setup

    private DcMotorEx intakeMotor, passthruMotor, flywheelMotor, motor4;
    private double intakeMotor_RPM, passthruMotor_RPM, flywheelMotor_RPM, motor4_RPM;

    // Servos Setup

    private Servo depolinatorServo;
    private CRServo servo2;
    private Servo flood;

    // States

    Map<String, Boolean> states = new HashMap<>(Map.of(
            "intakeOn", false,
            "intakeReverse", false,
            "launcherOn", false,
            "passOn", false,
            "depolinatorOnStorage", false,
            "depolinatorDown", false
    ));

    public void init(HardwareMap hardwareMap, Drive drive) {
        this.drive = drive;

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        passthruMotor = hardwareMap.get(DcMotorEx.class, "passthruMotor");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheelMotor");
        //motor4 = hardwareMap.get(DcMotorEx.class, "motor4");

        intakeMotor.setDirection(DcMotorEx.Direction.FORWARD);
        passthruMotor.setDirection(DcMotorEx.Direction.FORWARD);
        flywheelMotor.setDirection(DcMotorEx.Direction.REVERSE);
        //motor4.setDirection(DcMotorEx.Direction.REVERSE);

        intakeMotor_RPM = 0;
        passthruMotor_RPM = 0;
        flywheelMotor_RPM = 0;
        motor4_RPM = 0;

        intakeMotor.setPower(0.01);
        passthruMotor.setPower(0.01);
        flywheelMotor.setPower(0.01); 
        //motor4.setPower(0.01);

        depolinatorServo = hardwareMap.get(Servo.class, "depolinatorServo");
        //servo2 = hardwareMap.get(CRServo.class, "servo2");
        flood = hardwareMap.get(Servo.class, "flood");
        flood.setPosition(0);

        // Camera Setup (HuskyLens over I2C, configured with the name "huskylens")
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
    }

    // ---------------------------------------------------------------
    // AprilTag following
    //
    // This does NOT block. Call it once per loop iteration (e.g. every
    // pass through your TeleOp/Auto while-loop) and it will keep
    // rotating the robot in place so it faces the most recently seen
    // AprilTag. Call stopAprilTagFollowing() to stop turning.
    // ---------------------------------------------------------------

    /** Turns the robot to face the first AprilTag the HuskyLens sees. */
    public void followAprilTag() {
        followAprilTag(-1);
    }

    /**
     * Turns the robot to face a specific AprilTag id. If that tag isn't
     * currently visible, the robot stops turning until it is seen again.
     *
     * @param tagId the AprilTag id to track, or -1 to track whichever tag is seen first
     **/
    public void followAprilTag(int tagId) {
        HuskyLens.Block target = null;
        for (HuskyLens.Block block : huskyLens.blocks()) {
            if (tagId == -1 || block.id == tagId) {
                target = block;
                break;
            }
        }

        if (target == null) {
            stopAprilTagFollowing();
            return;
        }

        int error = target.x - (HUSKYLENS_FRAME_WIDTH / 2);
        double turnPower;
        if (Math.abs(error) <= APRILTAG_TURN_DEADBAND) {
            turnPower = 0;
        } else {
            turnPower = Range.clip(-error * APRILTAG_TURN_GAIN, -APRILTAG_MAX_TURN_POWER, APRILTAG_MAX_TURN_POWER);
        }

        drive.setDrivePower(new Pose2d(0, 0, turnPower));
    }

    /** Stops any rotation started by followAprilTag(). */
    public void stopAprilTagFollowing() {
        drive.setDrivePower(new Pose2d(0, 0, 0));
    }

    /** Returns every AprilTag currently visible to the HuskyLens. */
    public HuskyLens.Block[] getVisibleAprilTags() {
        return huskyLens.blocks();
    }

    // ---------------------------------------------------------------
    // Floodlight

    Map<String, Double> lightColours = new LinkedHashMap<>();
    {
        lightColours.put("intakeReverse", 0.3);         // Yellow
        lightColours.put("launcherOn", 0.61);             // Red / Azure
        lightColours.put("passOn", 0.38);                 // Sage / Green
        lightColours.put("intakeOn", 0.50);               // Green
        lightColours.put("depolinatorDown", 0.555);       // Cyan
        lightColours.put("depolinatorOnStorage", 0.722);  // Violet
    }
    public void setState(String stateName, boolean isActive) {
        if (states.containsKey(stateName)) {
            states.put(stateName, isActive);
            Floodlight();
        }
    }

    public void Floodlight() {
        // initial position
        double position = 1.0;

        for (Map.Entry<String, Double> entry : lightColours.entrySet()) {
            if (Boolean.TRUE.equals(states.getOrDefault(entry.getKey(), false))) {
                position = entry.getValue();
                // stop at the highest possible state (so we hopefully get the best fit state)
                break;
            }
        }

        flood.setPosition(position);
    }


    // ---------------------------------------------------------------
    // Motor Systems


    // Intake

    public void startIntake() {
        intakeMotor.setPower(1.0);
        setState("intakeOn", true);
    }

    public void stopIntake() {
        intakeMotor.setPower(0.01);
        setState("intakeOn", false);
        setState("intakeReverse", false);
    }

    public void reverseIntake() {
        intakeMotor.setPower(-1.0);
        setState("intakeReverse", true);
    }

    public void handleIntake(boolean intake, boolean reverse) {
        if (intake) {
            startIntake();
        } else if (reverse) {
            reverseIntake();
        } else {
            stopIntake();
        }
    }

    // Launcher

    public void startLauncher() {
        flywheelMotor.setPower(0.6);
        setState("launcherOn", true);
    }

    public void stopLauncher() {
        flywheelMotor.setPower(0.1);
        setState("launcherOn", false);
    }

    public void handleLauncher(boolean launcher) {
        if (launcher) {
            startLauncher();
        } else {
            stopLauncher();
        }
    }

    // Passthrough

    public void startPass() {
        passthruMotor.setPower(1.0);
        setState("passOn", true);
    }

    public void stopPass() {
        passthruMotor.setPower(0.01);
        setState("passOn", false);
    }

    public void handlePass(boolean pass) {
        if (pass) {
            startPass();
        } else {
            stopPass();
        }
    }

    // Climb

    /*
    public void climb() {
        motor4.setTargetPosition(1000);
        motor4.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor4.setPower(1.0);
    }

     */

    // ---------------------------------------------------------------
    // Servo Systems

    // depolinatorServo
    public void storeDepolinator() {
        depolinatorServo.setPosition(1.0);
        setState("depolinatorOnStorage", true);
    }

    public void setDepolinatorDown() {
        depolinatorServo.setPosition(0.0);
        setState("depolinatorOnStorage", false);
        setState("depolinatorDown", true);
    }

    public void setDepolinatorUp() {
        depolinatorServo.setPosition(0.0);
        setState("depolinatorOnStorage", false);
        setState("depolinatorDown", false);
    }

    private boolean lastDepolinatorButton = false;

    public void handleDepolinator(boolean buttonPressed) {
        if (buttonPressed && !lastDepolinatorButton) {
            boolean currentlyDown = Boolean.TRUE.equals(states.get("depolinatorDown"));
            if (currentlyDown) {
                setDepolinatorUp();
            } else {
                setDepolinatorDown();
            }
        }

        lastDepolinatorButton = buttonPressed;
    }

    // Servo2
    /*
    public void startServo2(boolean direction) {
        servo2.setDirection(direction ? CRServo.Direction.FORWARD : CRServo.Direction.REVERSE);
        servo2.setPower(1);
    }

    public void stopServo2() {
        servo2.setPower(0);
    }
    */
}
