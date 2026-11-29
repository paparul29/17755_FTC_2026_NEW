package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import java.util.function.Supplier;

@Configurable
public class ShootSequence extends CommandBase {

    //TODO: Cronometrar cuanto tarda en salir todo y ajustar
    public static double SHOOT_TIME_MS = 10000;

    private final Shooter m_shooter;
    private final Intake m_intake;
    private final Feeder m_feeder;

    private final Supplier<Double> interpolationVelo;

    private final ElapsedTime timer = new ElapsedTime();

    public ShootSequence(Shooter m_shooter, Intake m_intake, Feeder m_feeder,
                         Supplier<Double> interpolationVelo){
        this.m_shooter = m_shooter;
        this.m_intake = m_intake;
        this.m_feeder = m_feeder;
        this.interpolationVelo = interpolationVelo;

        addRequirements(m_shooter, m_intake, m_feeder);
    }

    @Override
    public void initialize(){
        timer.reset();
    }

    @Override
    public void execute(){
        double targetRPM = interpolationVelo.get();
        m_shooter.setInterpolatedShooterVelocity(targetRPM);

        if (m_shooter.isAtRPMs(targetRPM)) {
            m_feeder.feedPieces();
            m_intake.intakePieces();
        } else {
            m_feeder.stopFeeder();
            m_intake.stopIntake();
        }
    }

    @Override
    public void end(boolean interrupted){
        m_shooter.stopShooter();
        m_intake.stopIntake();
        m_feeder.stopFeeder();
    }

    @Override
    public boolean isFinished(){
        return timer.milliseconds() >= SHOOT_TIME_MS;
    }
}
