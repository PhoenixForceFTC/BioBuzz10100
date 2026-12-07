package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.outdated_code.kicker;

public class CombinedShooter {

    public basicTurretAim rotation;
    Transfer transfer;
    //gate pollenGate;
    public ShooterMotor shooter;
    gate gate;
    kicker kickerWheel;
    Gamepad gamepad;
    public hoodAngle hood;
    ElapsedTime firingSequenceTimer = new ElapsedTime(2);
    //ElapsedTime openTimer = new ElapsedTime();



    public CombinedShooter(String turretServo1, String turretServo2, String encoderName,
                                String shooterMotor, String gateServo, String transferMotor,
                                Telemetry t, HardwareMap h, Gamepad g1, Gamepad g2){
        gamepad = g1;
        rotation = new basicTurretAim(turretServo1, turretServo2, encoderName, t, h, g2);
        //pollenGate = new gate(gateServo, t, h, g);
        shooter = new ShooterMotor(shooterMotor, t, h, g2);
        gate = new gate(gateServo, t, h, g2);
        transfer = new Transfer(transferMotor, t, h, g1, g2);
        hood = new hoodAngle("hood", t, h, g2);
    }

    public void run(){
        shooter.shoot();
        rotation.run();
        transfer.run();
        //pollenGate.run();
        //kickerWheel.run();
        hood.run();

        if(gamepad.leftTriggerWasPressed()){
            firingSequenceTimer.reset();
//            pollenGate.open();
//            kickerWheel.forward();
//            transfer.forward();
        }
//        else if (gamepad.dpadLeftWasReleased()) {
//            pollenGate.close();
//            kickerWheel.stop();
//        }

        double time = firingSequenceTimer.seconds();
        if(time <= 0.2){
            //kickerWheel.stop();
            transfer.stop();
        }else if(time >= 0.2 && time <= 0.25) gate.open();
        else if(time >= 0.25 && time <= 0.3){
            //kickerWheel.forward();
            transfer.forward();
        }
        if (gamepad.leftTriggerWasReleased()) {
            //kickerWheel.stop();
            gate.close();
        }

        if(gamepad.xWasPressed()){
            transfer.forward();
            //kickerWheel.forward();
        }

//        if(gamepad.dpadLeftWasPressed()){
//            pollenGate.open();
//            kickerWheel.forward();
//            //openTimer.reset();
//        }
//
//        if(gamepad.dpadLeftWasReleased()){
//            pollenGate.close();
//            kickerWheel.backward();
//        }

    }

}
