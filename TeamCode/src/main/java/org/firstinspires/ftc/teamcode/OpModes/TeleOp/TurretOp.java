package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.CerboUtil.ShotCalculator;
import org.firstinspires.ftc.teamcode.Commands.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Commands.TurretCommand;
import org.firstinspires.ftc.teamcode.Commands.UseShooterPID;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@TeleOp
public class TurretOp extends CommandOpMode {

    private MecanumDrive m_drive;
    private Turret m_turret;
    private Shooter m_shooter;
    private Feeder m_feeder;
    private Intake m_intake;
    private GamepadEx g1;

    @Override
    public void initialize() {
        OpModeSetup.init(hardwareMap);

        m_drive = new MecanumDrive(hardwareMap, telemetry);
        m_turret = new Turret(hardwareMap, telemetry, false);
        m_intake = new Intake(hardwareMap);
        m_feeder = new Feeder(hardwareMap);
        m_shooter = new Shooter(hardwareMap, telemetry);

        g1 = new GamepadEx(gamepad1);

        m_drive.setDefaultCommand(new FieldCentricDrive(m_drive,
                () -> g1.getLeftY(),
                () -> -g1.getLeftX(),
                () -> -g1.getRightX()));

        g1.getGamepadButton(GamepadKeys.Button.START).whenPressed(() -> m_drive.resetHeading());

        g1.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whileHeld(new ParallelCommandGroup(
                            new UseShooterPID(m_shooter), //() -> shootingParameters().flywheelRPM),
                        new TurretCommand(m_drive, m_turret, telemetry)));

        g1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whileHeld(new StartEndCommand(
                        () -> { m_feeder.reverseFeeder(); m_intake.intakePieces(); },
                        this::stopIntakeAndFeeder,
                        m_intake, m_feeder));

        g1.getGamepadButton(GamepadKeys.Button.CIRCLE)
                .whileHeld(new StartEndCommand(
                        () -> { m_feeder.reverseFeeder(); m_intake.outTakePieces(); },
                        this::stopIntakeAndFeeder,
                        m_intake, m_feeder));

        new Trigger(() -> g1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.5)
                .whileActiveOnce(new StartEndCommand(
                        () -> { m_intake.intakePieces(); m_feeder.feedPieces(); },
                        this::stopIntakeAndFeeder,
                        m_intake, m_feeder));

        schedule(new RunCommand(() -> {
            PanelsTelemetry.INSTANCE.getTelemetry().update();
            telemetry.update();
        }));
    }

    /** RPM, distancia y angulo al goal segun la pose actual (tabla de interpolacion del ShotCalculator). */
    private ShotCalculator.ShootingParameters shootingParameters() {
        return ShotCalculator.getInstance().calculate(
                m_drive.getRobotPose(),
                m_drive.getRobotVelocity(),
                m_drive.goalToTrack(),
                true);
    }

    private void stopIntakeAndFeeder() {
        m_intake.stopIntake();
        m_feeder.stopFeeder();
    }
}
