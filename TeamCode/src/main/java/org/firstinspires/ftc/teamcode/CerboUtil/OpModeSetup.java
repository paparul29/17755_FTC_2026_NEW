package org.firstinspires.ftc.teamcode.CerboUtil;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;

public final class OpModeSetup {

    private OpModeSetup() {}

    /**
     * Llamar al INICIO de initialize() en cada CommandOpMode, antes de crear subsistemas.
     *
     * 1. Resetea el CommandScheduler (es estatico y sobrevive entre OpModes). Si un OpMode
     *    anterior fallo en initialize(), sus subsistemas a medio construir siguen registrados
     *    y su periodic() truena con NullPointerException en el siguiente OpMode.
     * 2. Activa bulk caching AUTO en todos los hubs para que las lecturas de encoders
     *    no hagan una transaccion USB cada una.
     */
    public static void init(HardwareMap hardwareMap) {
        CommandScheduler.getInstance().reset();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }
}
