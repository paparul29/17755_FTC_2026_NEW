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
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.Telemetry;

//@Configurable
public class Intake extends SubsystemBase {

    //Port 0
    private DcMotorEx intakeMotor;

    //4:1
    public Intake(HardwareMap hw){

        intakeMotor = hw.get(DcMotorEx.class, "intake");

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void intakePieces(){
        //setIntakeVelocity();
        intakeMotor.setPower(-1.0);
    }

    public void outTakePieces(){
        intakeMotor.setPower(1.0);
    }

    public void stopIntake(){
        intakeMotor.setPower(0.0);
    }

    public void setIntakePower(double power){
        intakeMotor.setPower(power);
    }

    @Override
    public void periodic(){}
}
