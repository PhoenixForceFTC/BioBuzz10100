package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Descorer {

    private Servo descorerServo;
    private Telemetry telemetryInternal;
    private Gamepad gamepad;
    double upPosition = 0.085;
    double downPosition = 0.465;
    boolean isUp = false;
    double position = 0.1;



    public Descorer(String servo1, Telemetry t, HardwareMap h, Gamepad g) {
        descorerServo = h.get(Servo.class, servo1);
        telemetryInternal = t;
        gamepad = g;
    }

    public void run() {
        if(gamepad.rightStickButtonWasPressed()){
            isUp = true;
        } else if (gamepad.leftStickButtonWasPressed()) {
            isUp = false;
        }
        if(isUp){
            position = upPosition;
        }
        if(!isUp){
            position = downPosition;
        }

//        if(gamepad.xWasPressed()){
//            position = 0.75;
//        }

        descorerServo.setPosition(position);

        telemetryInternal.addData("descorer position:\t", position);
    }
}