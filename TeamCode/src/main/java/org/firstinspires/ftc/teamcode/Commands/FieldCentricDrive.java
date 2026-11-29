package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;

import java.util.function.Supplier;

public class FieldCentricDrive extends CommandBase {

    private final MecanumDrive m_drive;

    Supplier<Double> forward, lateral, turn;

    public FieldCentricDrive(MecanumDrive m_drive, Supplier<Double>  forward, Supplier<Double>  lateral, Supplier<Double> turn){
        this.m_drive = m_drive;
        this.forward = forward;
        this.lateral = lateral;
        this.turn = turn;

        addRequirements(m_drive);
    }

    @Override
    public void initialize(){}

    @Override
    public void execute(){
        m_drive.setFieldOrientedDrive(forward.get(), lateral.get(), turn.get());
    }

    @Override
    public void end(boolean isInterrupted){}

    @Override
    public boolean isFinished(){
        return false;
    }
}
