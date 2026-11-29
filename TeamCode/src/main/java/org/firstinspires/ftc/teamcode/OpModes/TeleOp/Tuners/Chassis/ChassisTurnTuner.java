package org.firstinspires.ftc.teamcode.OpModes.TeleOp.Tuners.Chassis;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.CerboUtil.Drawing;
import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Gira en su lugar entre 0 grados y ANGLE grados, cada PERIOD_MS.
 *
 * Tunea (Panels -> Configurables -> ForesightTunables):
 *   - En vivo: HEADING_KP
 *   - Al reiniciar el OpMode: HEADING_BRAKE_LINEAR / HEADING_BRAKE_QUADRATIC
 * En la grafica compara "Heading" con "Target": si se pasa y oscila -> baja HEADING_KP o sube el frenado;
 * si llega lento o se queda corto -> sube HEADING_KP.
 * Prueba angulos chicos (15-30) y grandes (90-180).
 */
@Configurable
@TeleOp(name = "Chassis Turn Tuner", group = "Chassis Tuners")
public class ChassisTurnTuner extends LinearOpMode {

    public static double ANGLE = 90.0;      // grados (se lee en cada cambio, editable en vivo)
    public static double PERIOD_MS = 2500;  // tiempo en cada angulo

    private static final Pose START = new Pose(72, 72, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        OpModeSetup.init(hardwareMap);

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(START);
        Drawing.init();
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        waitForStart();

        boolean atAngle = false;
        double targetDeg = 0;
        follower.hold(START);
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            if (timer.milliseconds() >= PERIOD_MS) {
                atAngle = !atAngle;
                targetDeg = atAngle ? ANGLE : 0.0;
                // Mantiene la posicion inicial (x, y) y solo cambia el heading
                follower.hold(new Pose(START.x(), START.y(), Math.toRadians(targetDeg)));
                timer.reset();
            }

            follower.update();
            double headingDeg = Math.toDegrees(follower.pose().heading());
            double errorDeg = angleWrapDeg(targetDeg - headingDeg);

            telemetry.addData("Target (deg)", targetDeg);
            telemetry.addData("Heading (deg)", headingDeg);
            telemetry.addData("Error (deg)", errorDeg);
            telemetry.update();

            panels.addData("Target", targetDeg);
            panels.addData("Heading", angleWrapDeg(headingDeg));
            panels.addData("Error", errorDeg);
            panels.update();

            Drawing.drawDebug(follower);
        }
    }

    private static double angleWrapDeg(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }
}
