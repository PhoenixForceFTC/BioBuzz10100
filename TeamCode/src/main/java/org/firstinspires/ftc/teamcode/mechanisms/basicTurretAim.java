package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class basicTurretAim{

    public Servo turretServo1;
    public Servo turretServo2;
    public DcMotorEx encoder; // in intake in config
    private Telemetry telemetryInternal;
    private Gamepad gamepad;
    public double position = 0.5;
    double currentPos = position;
    double speed = 0.005;
    double RotSpeed = 0.02;

    public double getEncoderPosition(){
        double encoderPos = encoder.getCurrentPosition();
        encoderPos = encoderPos/22118; // fraction of rotation
        return encoderPos;
    }

    public basicTurretAim(String servo1, String servo2, String encoderName, Telemetry t, HardwareMap h, Gamepad g) {
        turretServo1 = h.get(Servo.class, servo1);
        turretServo2 = h.get(Servo.class, servo2);
        encoder = h.get(DcMotorEx.class, encoderName);
        telemetryInternal = t;
        gamepad = g;
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void moveToPosition(double targetPosition){
        position = targetPosition;
    }

    public void run() {
        if(gamepad.left_stick_x > 0.08){
            position = Math.min(1, Math.max(0, position + speed));
        } else if (gamepad.left_stick_x < -0.08){
            position = Math.min(1, Math.max(0, position - speed));
        }

        if(gamepad.aWasPressed()){
            speed = Math.min(0.015, speed+0.001);
        } else if(gamepad.bWasPressed()){
            speed = Math.max(0.001, speed-0.001);
        }

//        if(gamepad.xWasPressed()){
//            position = 0.75;
//        }

        double error = position - currentPos;
        currentPos += Math.max(-RotSpeed, Math.min(RotSpeed, error));

        turretServo1.setPosition(currentPos);
        turretServo2.setPosition(currentPos);

        telemetryInternal.addData("turret target position:\t", position);
        telemetryInternal.addData("turret speed:\t", speed);
        telemetryInternal.addData("encoder pos:\t", getEncoderPosition());
    }
}
