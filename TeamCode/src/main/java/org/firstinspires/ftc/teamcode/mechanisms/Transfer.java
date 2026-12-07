package org.firstinspires.ftc.teamcode.mechanisms;



import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Transfer {

    private DcMotorEx TransferMotor;

    private boolean on = false;

    //private boolean direction = true;

    private double forwardPower = 1.0;
    private double reversePower = -1.0;
    boolean firstFrame = true;

    private Telemetry telemetry;

    private HardwareMap hardwareMap;

    private Gamepad gamepad1;
    private Gamepad gamepad2;

    public Transfer(String transfername, Telemetry t, HardwareMap h, Gamepad g1, Gamepad g2){

        telemetry = t;

        hardwareMap = h;

        gamepad1 = g1;
        gamepad2 = g2;

        TransferMotor = hardwareMap.get(DcMotorEx.class, transfername);

        TransferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        TransferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        TransferMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    public void forward(){
        TransferMotor.setPower(forwardPower);
    }

    public void backward(){
        TransferMotor.setPower(reversePower);
    }

    public void stop(){
        TransferMotor.setPower(0);
    }

    public void run(){

        if(firstFrame){
            firstFrame = false;
            forward();
        }

        if(gamepad2.left_trigger > 0.05/* || gamepad1.left_trigger > 0.05*/){
            //direction = true;
            forward();
        }

        if(gamepad2.right_trigger > 0.05){
            backward();
        }
        if(gamepad2.y/* || gamepad1.right_trigger > 0.058*/){
            stop();
        }

        if(gamepad1.bWasPressed()){
            if(TransferMotor.getPower() != 0){
                stop();
            }else{
                forward();
            }
        }

//        double velocity = (TransferMotor.getVelocity()/28) *60;
//        if(velocity < 2000){
//            stop();
//        }

    }

}
