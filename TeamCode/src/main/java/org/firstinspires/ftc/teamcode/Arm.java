package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

public class Arm {
    public static void armPosition(boolean a,Servo l, Servo r){
        if (a){
            l.setPosition(.35);
            r.setPosition(.65);
        }
        else{
            l.setPosition(0);
            r.setPosition(1);
        }
    }
}
