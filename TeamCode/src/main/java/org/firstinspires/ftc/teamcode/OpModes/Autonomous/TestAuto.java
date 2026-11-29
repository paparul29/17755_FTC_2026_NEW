package org.firstinspires.ftc.teamcode.OpModes.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.teamcode.CerboUtil.AutoPaths.TestPath;
import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.CerboUtil.ShotCalculator;
import org.firstinspires.ftc.teamcode.Commands.AutoCommands.AutoSequences.TestAutoSequence;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@Autonomous
public class TestAuto extends CommandOpMode {

    private MecanumDrive m_drive;
    private Intake m_intake;
    private Feeder m_feeder;
    private Turret m_turret;
    private FlowerSubsystem m_flower;
    private Shooter m_shooter;

    private TestPath autoPath = new TestPath();

    @Override
    public void initialize() {
        OpModeSetup.init(hardwareMap);

        m_drive = new MecanumDrive(hardwareMap, telemetry);
        m_intake = new Intake(hardwareMap);
        m_feeder = new Feeder(hardwareMap);
        m_turret = new Turret(hardwareMap, telemetry, false);
        m_flower = new FlowerSubsystem(hardwareMap);
        m_shooter = new Shooter(hardwareMap, telemetry);

        register(m_drive);

        m_drive.getFollower().setPose(autoPath.startPose());

        TestAutoSequence sequence = new TestAutoSequence(m_drive, m_intake, m_feeder,
                m_turret, m_flower, m_shooter, autoPath, telemetry,
                () -> shootingParameters().flywheelRPM);

        schedule(new ParallelCommandGroup(sequence));

        schedule(new RunCommand(() -> {
            telemetry.update();
        }));
    }

    private ShotCalculator.ShootingParameters shootingParameters() {
        return ShotCalculator.getInstance().calculate(
                m_drive.getRobotPose(),
                m_drive.getRobotVelocity(),
                m_drive.goalToTrack(),
                true);
    }
}
