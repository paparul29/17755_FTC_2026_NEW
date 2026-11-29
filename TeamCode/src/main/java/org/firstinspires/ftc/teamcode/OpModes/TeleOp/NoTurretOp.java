package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.CerboUtil.ShotCalculator;
import org.firstinspires.ftc.teamcode.Commands.AimDriveCommand;
import org.firstinspires.ftc.teamcode.Commands.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Commands.TurretCommand;
import org.firstinspires.ftc.teamcode.Commands.UseShooterPID;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@TeleOp
public class NoTurretOp extends CommandOpMode {

    private MecanumDrive m_drive;
    private Shooter m_shooter;
    private Feeder m_feeder;
    private Intake m_intake;
    //In case of no turret usage, comment this line
    //private Turret m_turret;
    private FlowerSubsystem m_flower;
    private GamepadEx g1;

    @Override
    public void initialize() {
        OpModeSetup.init(hardwareMap);

        m_drive = new MecanumDrive(hardwareMap, telemetry);
        m_intake = new Intake(hardwareMap);
        m_feeder = new Feeder(hardwareMap);
        m_shooter = new Shooter(hardwareMap, telemetry);
        //And this one
        //m_turret = new Turret(hardwareMap, telemetry, true);
        m_flower = new FlowerSubsystem(hardwareMap);

        g1 = new GamepadEx(gamepad1);

        m_drive.setDefaultCommand(new FieldCentricDrive(m_drive,
                () -> g1.getLeftY(),
                () -> -g1.getLeftX(),
                () -> -g1.getRightX()));

        g1.getGamepadButton(GamepadKeys.Button.START).whenPressed(() -> m_drive.resetHeading());

      /*  g1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whileHeld(new ParallelCommandGroup(
                        new UseShooterPID(m_shooter), //() -> shootingParameters().flywheelRPM),
                        new AimDriveCommand(m_drive,
                                () -> g1.getLeftY(),
                                () -> -g1.getLeftX(),
                                telemetry)));

       */

        g1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whileHeld(new UseShooterPID(m_shooter));


        g1.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whileHeld(new SequentialCommandGroup(
                        new InstantCommand(() -> m_feeder.reverseFeeder(), m_feeder),
                        new WaitCommand(200),
                        new InstantCommand(() -> m_intake.intakePieces(), m_intake)));

        g1.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenReleased(this::stopIntakeAndFeeder);

        g1.getGamepadButton(GamepadKeys.Button.CIRCLE)
                .whileHeld(new StartEndCommand(
                        () -> { m_feeder.reverseFeeder(); m_intake.outTakePieces(); },
                        this::stopIntakeAndFeeder,
                        m_intake, m_feeder));

        g1.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(() -> m_flower.reset());

        g1.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(() -> m_flower.flower());

      /*  new Trigger(() -> g1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.3)
                .whileActiveOnce(new StartEndCommand(
                        () -> { m_intake.outTakePieces(); m_feeder.reverseFeeder(); },
                        this::stopIntakeAndFeeder,
                        m_intake, m_feeder));

       */

        g1.getGamepadButton(GamepadKeys.Button.Y)
                .whileHeld(new StartEndCommand(
                        () -> { m_intake.intakePieces(); m_feeder.feedPieces(); },
                        this::stopIntakeAndFeeder,
                        m_intake, m_feeder));

        schedule(new RunCommand(() -> {
            PanelsTelemetry.INSTANCE.getTelemetry().update();
            telemetry.update();
        }));
    }

    private void stopIntakeAndFeeder() {
        m_intake.stopIntake();
        m_feeder.stopFeeder();
    }

    private ShotCalculator.ShootingParameters shootingParameters() {
        return ShotCalculator.getInstance().calculate(
                m_drive.getRobotPose(),
                m_drive.getRobotVelocity(),
                m_drive.goalToTrack(),
                true);
    }
}
