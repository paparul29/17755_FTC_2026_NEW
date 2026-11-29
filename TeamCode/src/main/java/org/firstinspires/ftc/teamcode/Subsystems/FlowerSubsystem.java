package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class FlowerSubsystem extends SubsystemBase {

    private final ServoEx leftServo, rightServo;

    public FlowerSubsystem (HardwareMap hw){
        //left Expansion 0
        leftServo = new ServoEx(hw, "l_servo", 0, 180);

        //right Control 0
        rightServo = new ServoEx(hw, "r_servo", 0, 180);

        leftServo.setInverted(true);
        rightServo.setInverted(false);

    }

    public void flower(){
        leftServo.set(150);
        rightServo.set(150);
    }

    public void reset(){
        leftServo.set(0);
        rightServo.set(0);
    }

    public boolean isAtTarget(){
        return leftServo.get() == 150;
    }

    @Override
    public void periodic(){}
}
