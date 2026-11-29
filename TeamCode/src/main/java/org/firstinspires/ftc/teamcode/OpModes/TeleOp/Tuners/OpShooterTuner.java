package org.firstinspires.ftc.teamcode.OpModes.TeleOp.Tuners;

import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.Commands.UseShooterPID;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@TeleOp (name = "Shooter Tuner", group = "Tuners")
public class OpShooterTuner extends CommandOpMode {

    private Shooter m_shooter;
    private GamepadEx g1;
    //ds

    @Override
    public void initialize() {
        OpModeSetup.init(hardwareMap);

        m_shooter = new Shooter(hardwareMap, telemetry);

        g1 = new GamepadEx(gamepad1);

        g1.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whileHeld(new UseShooterPID(m_shooter));

        schedule(new RunCommand(() -> {
            PanelsTelemetry.INSTANCE.getTelemetry().update();
            telemetry.update();
        }));
    }
}
