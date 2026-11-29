package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.Telemetry;

//@Configurable
public class Feeder extends SubsystemBase {

    //Port 3
    private DcMotorEx feederMotor;

    //4:1
    public Feeder(HardwareMap hw){
        feederMotor = hw.get(DcMotorEx.class, "feeder");

        feederMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        feederMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void stopFeeder(){
        feederMotor.setPower(0.0);
    }

    public void feedPieces(){
        //setFeederVelocity();
        feederMotor.setPower(1.0);
    }

    public void reverseFeeder(){
        feederMotor.setPower(-1.0);
    }

    public void setFeederPower(double power){
        feederMotor.setPower(power);
    }

    @Override
    public void periodic(){}
}
