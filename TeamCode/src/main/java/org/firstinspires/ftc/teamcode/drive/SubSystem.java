package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Camera;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.LEDs.Floodlight;



@Config
public class SubSystem extends SampleMecanumDrive {



    // Motors Addresses

    private DcMotorEx motor1, motor2, motor3, motor4;


    motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
    motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
    motor3 = hardwareMap.get(DcMotorEx.class, "motor3");
    motor4 = hardwareMap.get(DcMotorEx.class, "motor4");

    motor1.setDirection(DcMotorEx.Direction.FORWARD);
    motor2.setDirection(DcMotorEx.Direction.FORWARD);
    motor3.setDirection(DcMotorEx.Direction.REVERSE);
    motor4.setDirection(DcMotorEx.Direction.REVERSE);

    motor1_RPM = 0;
    motor2_RPM = 0;
    motor3_RPM = 0;
    motor4_RPM = 0;


    // Servos Addresses

    private Servo servo1;
    private CRServo servo2;

    servo1 = hardwareMap.get(Servo.class, "servo1");
    servo2 = hardwareMap.get(CRServo.class, "servo2");


    // Camera Addresses

    private Camera camera1;

    








}