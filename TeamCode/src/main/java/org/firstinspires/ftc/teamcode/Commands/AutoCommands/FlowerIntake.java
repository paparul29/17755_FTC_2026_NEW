package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;

@Configurable
public class FlowerIntake extends CommandBase {

    public static double FLOWER_DEPLOY_MS = 300;

    private final FlowerSubsystem m_flower;
    private final Intake m_intake;
    private final Feeder m_feeder;

    private final ElapsedTime timer = new ElapsedTime();

    public FlowerIntake(FlowerSubsystem m_flower, Intake m_intake, Feeder m_feeder){
        this.m_flower = m_flower;
        this.m_intake = m_intake;
        this.m_feeder = m_feeder;

        addRequirements(m_flower, m_intake, m_feeder);
    }

    @Override
    public void initialize(){
        m_flower.flower();
        timer.reset();
    }

    @Override
    public void execute(){
        if (timer.milliseconds() >= FLOWER_DEPLOY_MS) {
            m_intake.intakePieces();
            m_feeder.reverseFeeder();
        }
    }

    @Override
    public void end(boolean interrupted){
        m_intake.stopIntake();
        m_feeder.stopFeeder();
    }

    @Override
    public boolean isFinished(){
        return false;
    }
}
