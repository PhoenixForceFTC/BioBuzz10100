package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class shotBlocker {

    public CRServo shotBlockerServo;
    public AnalogInput encoderVals;
    private Telemetry telemetryInternal;
    private Gamepad gamepad;
//    public double position = 0.5;
    double currentPos = 0;
    double startPos = 0;
    boolean up = false;
    boolean firstFrame = true;
//    double speed = 0.005;
//    double RotSpeed = 0.02;

    public shotBlocker(String servo, String inputName, Telemetry t, HardwareMap h, Gamepad g) {
        shotBlockerServo = h.get(CRServo.class, servo);
        //encoder = h.get(DcMotorEx.class, encoderName);
        telemetryInternal = t;
        gamepad = g;
        encoderVals = h.get(AnalogInput.class, inputName);
        encoderVals.resetDeviceConfigurationForOpMode();
    }

//    public void moveToPosition(double targetPosition){
//        position = targetPosition;
//    }

    public void run() {
        if(gamepad.leftStickButtonWasPressed() || gamepad.rightStickButtonWasPressed()){
            up = !up;
        }

//        if(gamepad.xWasPressed()){
//            position = 0.75;
//        }



        double detectedPos = Math.max(0.0, Math.min(1.0, encoderVals.getVoltage() / 3.3));
        if(firstFrame){
            firstFrame = false;
            currentPos = detectedPos + 1;   // was: currentPos = detectedPos;
            startPos = currentPos;          // new line
            while (currentPos < 0) {currentPos += 1;} // the 0 floor causes bugs
        }
        double currentPosDecimalPart = currentPos % 1;
        int currentPosWholePart = (int) (currentPos/1);

        // we assume position doesn't change too much between loops
        if(Math.abs(currentPosDecimalPart -detectedPos) <= 0.5){
            currentPos = currentPosWholePart + detectedPos;
        }else{ // if wraparound occurs
            if (currentPosDecimalPart > 0.5){ // wrapped up
                currentPos = currentPosWholePart + detectedPos + 1;
            }else if(currentPosDecimalPart < 0.5){ // wrapped down
                currentPos = currentPosWholePart + detectedPos - 1;
            }
        }
        currentPos = Math.max(0, currentPos);

        if(up && currentPos < startPos + 2.75 - 0.02){          // was: currentPos < 2.75
            shotBlockerServo.setPower(0.5);
        } else if (!up && currentPos > startPos + 0.02) {      // was: currentPos > 0
            shotBlockerServo.setPower(-0.5);
        } else{
            shotBlockerServo.setPower(0);
        }

        telemetryInternal.addData("Current Position:\t", currentPos);
        telemetryInternal.addData("Encoder Position:\t", detectedPos);
    }
}
