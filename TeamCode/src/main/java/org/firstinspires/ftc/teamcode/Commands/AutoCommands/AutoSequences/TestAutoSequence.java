package org.firstinspires.ftc.teamcode.Commands.AutoCommands.AutoSequences;

import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.CerboUtil.AutoPaths.TestPath;
import org.firstinspires.ftc.teamcode.Commands.AutoCommands.FlowerIntake;
import org.firstinspires.ftc.teamcode.Commands.AutoCommands.ShootSequence;
import org.firstinspires.ftc.teamcode.Commands.TurretCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

import java.util.function.Supplier;

public class TestAutoSequence extends SequentialCommandGroup {
    private MecanumDrive m_drive;
    private Intake m_intake;
    private Feeder m_feeder;
    private Turret m_turret;
    private FlowerSubsystem m_flower;
    private Shooter m_shooter;

    private TestPath paths;

    private Telemetry telemetry;

    Supplier<Double> interpolationvelo;

    public TestAutoSequence(MecanumDrive m_drive, Intake m_intake, Feeder m_feeder,
                            Turret m_turret, FlowerSubsystem m_flower,
                            Shooter m_shooter, TestPath paths, Telemetry telemetry,
                            Supplier<Double> interpolationVelo){
        this.m_drive = m_drive;
        this.m_intake = m_intake;
        this.m_feeder = m_feeder;
        this.m_turret = m_turret;
        this.m_flower = m_flower;
        this.m_shooter = m_shooter;
        this.interpolationvelo = interpolationVelo;

        this.paths = paths;

        this.telemetry = telemetry;

        addRequirements(m_drive, m_intake, m_feeder, m_turret, m_flower, m_shooter);

        addCommands(
                /*new ParallelDeadlineGroup(
                        new ShootSequence(m_shooter, m_intake, m_feeder, interpolationVelo),
                        new TurretCommand(m_drive, m_turret, telemetry)
                ),*/
                new FollowPathCommand(m_drive.getFollower(), paths.path1()),
                new FollowPathCommand(m_drive.getFollower(), paths.path2()),
                new FollowPathCommand(m_drive.getFollower(), paths.path3()),
                new FollowPathCommand(m_drive.getFollower(), paths.path4()),
                /*new ParallelDeadlineGroup(
                        new FollowPathCommand(m_drive.getFollower(), paths.path3()),
                        new FlowerIntake(m_flower, m_intake, m_feeder)
                ),*/
               /* new ParallelCommandGroup(
                        new InstantCommand(m_flower::reset),
                        new FollowPathCommand(m_drive.getFollower(), paths.path4())
                ),*/
                new FollowPathCommand(m_drive.getFollower(), paths.path5())
                /*new ParallelDeadlineGroup(
                        new ShootSequence(m_shooter, m_intake, m_feeder, interpolationVelo),
                        new TurretCommand(m_drive, m_turret, telemetry)
                )*/
        );
    }
}
