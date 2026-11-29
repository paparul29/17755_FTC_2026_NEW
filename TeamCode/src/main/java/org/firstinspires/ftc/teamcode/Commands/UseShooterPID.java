package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import java.util.function.DoubleSupplier;

public class UseShooterPID extends CommandBase {

    private final Shooter m_shooter;

    private final DoubleSupplier rpmSupplier;

    public UseShooterPID(Shooter m_shooter){
        this(m_shooter, null);
    }

    public UseShooterPID(Shooter m_shooter, DoubleSupplier rpmSupplier){
        this.m_shooter = m_shooter;
        this.rpmSupplier = rpmSupplier;

        addRequirements(m_shooter);
    }

    @Override
    public void initialize(){}

    @Override
    public void execute(){
        if (rpmSupplier == null) {
            m_shooter.setDashboardShooterVelocity();
        } else {
            m_shooter.setInterpolatedShooterVelocity(rpmSupplier.getAsDouble());
        }
    }

    @Override
    public void end(boolean interrupted){
        m_shooter.stopShooter();
    }

    @Override
    public boolean isFinished(){
        return false;
    }
}
