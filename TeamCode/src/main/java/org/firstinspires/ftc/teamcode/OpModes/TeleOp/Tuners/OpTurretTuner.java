package org.firstinspires.ftc.teamcode.OpModes.TeleOp.Tuners;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@TeleOp (name = "Turret Tuner", group = "Tuners")
public class OpTurretTuner extends CommandOpMode {

    private Turret m_turret;
    private GamepadEx g1;

    @Override
    public void initialize() {
        OpModeSetup.init(hardwareMap);

        m_turret = new Turret(hardwareMap, telemetry, false);
        g1 = new GamepadEx(gamepad1);

        // SOLO PRUEBAS: control conectado a la compu via Panels (widget Gamepad).
        // Copia su estado a gamepad1 cada ciclo. No usar en OpModes de competencia.
        schedule(new RunCommand(() ->
                gamepad1.copy(PanelsGamepad.INSTANCE.getFirstManager().getAsFTCGamepad())));

        //Home Pose
        g1.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(() -> m_turret.setDebugTurretPos());

        //Turret Off
        g1.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(() -> m_turret.stopTurret());

        //Prueba de kS (sin PID): mantener DPAD derecha = +TEST_POWER, izquierda = -TEST_POWER
        g1.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> m_turret.applyTestPower(1))
                .whenReleased(() -> m_turret.stopTurret());

        g1.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> m_turret.applyTestPower(-1))
                .whenReleased(() -> m_turret.stopTurret());

        schedule(new RunCommand(() -> {
            PanelsTelemetry.INSTANCE.getTelemetry().update();
            telemetry.update();
        }));

    }
}
