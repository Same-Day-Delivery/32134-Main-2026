package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.drive.Drive;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.hardware.dfrobot.HuskyLens;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Map;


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

    // Comma-separated AprilTag ids that make up the hive cluster you want to face,
// e.g. "1,2,3". Leave empty to lock onto any visible tag.
    public static String LOCKON_TAG_IDS = "";

    // If the tag disappears, hold the last known heading correction this long (ms)
// before handing turning back to the driver.
    public static long LOCKON_LOST_TIMEOUT_MS = 200;

    private boolean lockOnEnabled = false;
    private boolean lastLockOnButton = false;

    private String parsedIdsSource = null;
    private java.util.Set<Integer> lockOnIds = new java.util.HashSet<>();

    private double lastTurnPower = 0;
    private long lastSeenTimeMs = 0;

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
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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
// Lock-on (face the hive cluster while driving)
// ---------------------------------------------------------------

    /** Rising-edge toggle. Call every loop with a button, e.g. gamepad1.right_bumper. */
    public void handleLockOn(boolean button) {
        if (button && !lastLockOnButton) {
            lockOnEnabled = !lockOnEnabled;
            if (!lockOnEnabled) {
                lastTurnPower = 0;
            }
        }
        lastLockOnButton = button;
    }

    public boolean isLockOnEnabled() {
        return lockOnEnabled;
    }

    private void refreshLockOnIds() {
        if (LOCKON_TAG_IDS.equals(parsedIdsSource)) return;
        parsedIdsSource = LOCKON_TAG_IDS;
        lockOnIds.clear();
        for (String part : LOCKON_TAG_IDS.split(",")) {
            part = part.trim();
            if (part.isEmpty()) continue;
            try {
                lockOnIds.add(Integer.parseInt(part));
            } catch (NumberFormatException ignored) { }
        }
    }

    /**
     * Returns the average x of all visible tags in the cluster, or NaN if none.
     * Averaging the whole cluster keeps aim steady when a tag is blocked or
     * partly out of frame.
     */
    private double getClusterCenterX() {
        refreshLockOnIds();
        double sum = 0;
        int count = 0;
        for (HuskyLens.Block block : huskyLens.blocks()) {
            if (lockOnIds.isEmpty() || lockOnIds.contains(block.id)) {
                sum += block.x;
                count++;
            }
        }
        return count == 0 ? Double.NaN : sum / count;
    }

    /**
     * Call once per loop INSTEAD of drive.setDrivePower(...) in TeleOp.
     * - Lock-on OFF: passes all three inputs straight through (normal driving).
     * - Lock-on ON : uses forward/strafe from the driver, but heading is
     *   controlled by the camera so the robot keeps facing the cluster.
     *   If the cluster is lost, the driver's manual turn is used again.
     *
     * @param forward  robot-centric forward power (-1..1)
     * @param strafe   robot-centric left power (Road Runner: +y is left)
     * @param manualTurn driver's turn power (+ = counterclockwise)
     */
    public void driveWithLockOn(double forward, double strafe, double manualTurn) {
        double turn = manualTurn;

        if (lockOnEnabled) {
            double centerX = getClusterCenterX();
            long now = System.currentTimeMillis();

            if (!Double.isNaN(centerX)) {
                double error = centerX - (HUSKYLENS_FRAME_WIDTH / 2.0);
                if (Math.abs(error) <= APRILTAG_TURN_DEADBAND) {
                    lastTurnPower = 0;
                } else {
                    // Tag right of center -> negative (clockwise) turn
                    lastTurnPower = Range.clip(-error * APRILTAG_TURN_GAIN,
                            -APRILTAG_MAX_TURN_POWER, APRILTAG_MAX_TURN_POWER);
                }
                lastSeenTimeMs = now;
                turn = lastTurnPower;
            } else if (now - lastSeenTimeMs <= LOCKON_LOST_TIMEOUT_MS) {
                turn = lastTurnPower;      // brief dropout: keep correcting
            }
            // else: cluster lost, fall through to the driver's manual turn
        }

        drive.setDrivePower(new Pose2d(forward, strafe, turn));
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
    private boolean lastIntakeButton = false;

    public void handleIntake(boolean intake, boolean reverse) {
        if (intake && !lastIntakeButton) {
            boolean intakeOn = Boolean.TRUE.equals(states.get("intakeOn"));
            setState("intakeOn", !intakeOn);
        }
        lastIntakeButton = intake;

        if (reverse) {
            reverseIntake();
        } else if (Boolean.TRUE.equals(states.get("intakeOn"))) {
            startIntake();
        } else {
            stopIntake();
        }
    }

    // Launcher

    public void startLauncher() {
        flywheelMotor.setPower(0.5);
        setState("launcherOn", true);
    }

    public void stopLauncher() {
        flywheelMotor.setPower(0.1);
        setState("launcherOn", false);
    }

    private boolean lastLaunchButton = false;

    public void handleLauncher(boolean launcher) {
        if (launcher && !lastLaunchButton) {
            boolean isOn = Boolean.TRUE.equals(states.get("launcherOn"));
            if (isOn) {
                stopLauncher();
            } else {
                startLauncher();
            }
        }

        lastLaunchButton = launcher;
    }

    public double getLauncherVelocity() {
        return flywheelMotor.getVelocity();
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
        depolinatorServo.setPosition(0.3);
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
