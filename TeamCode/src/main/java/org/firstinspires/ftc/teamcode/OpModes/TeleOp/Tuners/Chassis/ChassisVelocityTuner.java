package org.firstinspires.ftc.teamcode.OpModes.TeleOp.Tuners.Chassis;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayDeque;

/**
 * Mide (igual que el Foresight Tuner de Pedro):
 *   - Velocidad maxima: maneja a potencia 1 hasta DISTANCE pulgadas y promedia las ultimas lecturas.
 *   - Deceleracion natural: al llegar, suelta los motores (float) y mide cuanto tarda en frenar.
 *
 * A = prueba FORWARD (necesita DISTANCE + ~30" libres al frente)
 * B = prueba STRAFE  (necesita DISTANCE + ~30" libres a la IZQUIERDA)
 *
 * Copia los resultados a ForesightTunables:
 *   MAX_FORWARD_VELOCITY / FORWARD_DECELERATION, MAX_STRAFE_VELOCITY / STRAFE_DECELERATION
 * Corre cada prueba 3 veces (regresando el robot a mano) y usa el promedio.
 */
@Configurable
@TeleOp(name = "Chassis Velocity Tuner", group = "Chassis Tuners")
public class ChassisVelocityTuner extends LinearOpMode {

    public static double DISTANCE = 48.0;         // pulgadas a potencia maxima
    public static int RECORD_NUMBER = 10;         // lecturas promediadas para la velocidad maxima
    public static double STOPPED_VELOCITY = 1.0;  // in/s: por debajo de esto se considera detenido

    private Localizer localizer;
    private Mecanum drivetrain;
    private TelemetryManager panels;

    private String lastResult = "Sin pruebas todavia";

    @Override
    public void runOpMode() throws InterruptedException {
        OpModeSetup.init(hardwareMap);

        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addLine("A = Forward | B = Strafe (hacia la izquierda)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            localizer.update();

            if (gamepad1.a) {
                runTest(true);
            } else if (gamepad1.b) {
                runTest(false);
            }

            telemetry.addLine("A = Forward | B = Strafe (hacia la izquierda)");
            telemetry.addLine(lastResult);
            telemetry.update();
        }

        drivetrain.stop();
    }

    private void runTest(boolean forward) {
        String axis = forward ? "Forward" : "Strafe";
        DrivePowers power = forward ? new DrivePowers(1, 0, 0) : new DrivePowers(0, 1, 0);

        ArrayDeque<Double> velocities = new ArrayDeque<>();
        for (int i = 0; i < RECORD_NUMBER; i++) velocities.add(0.0);

        localizer.setPose(Pose.zero());
        localizer.update();

        // ---------- Fase 1: potencia maxima hasta DISTANCE ----------
        while (opModeIsActive()) {
            localizer.update();
            double traveled = forward ? localizer.pose().x() : localizer.pose().y();
            if (Math.abs(traveled) >= DISTANCE) break;

            drivetrain.drive(power, true);
            velocities.addLast(Math.abs(axisVelocity(forward)));
            velocities.removeFirst();
        }

        double maxVelocity = 0;
        for (double v : velocities) maxVelocity += v;
        maxVelocity /= velocities.size();

        // ---------- Fase 2: soltar motores (float) y medir deceleracion ----------
        drivetrain.stop(false);
        double previousVelocity = axisVelocity(forward);
        long previousTime = System.nanoTime();
        double accelSum = 0;
        int accelCount = 0;

        while (opModeIsActive()) {
            localizer.update();
            drivetrain.stop(false);

            double velocity = axisVelocity(forward);
            long now = System.nanoTime();
            double dt = (now - previousTime) / 1e9;
            if (dt > 0) {
                accelSum += (velocity - previousVelocity) / dt;
                accelCount++;
            }
            previousVelocity = velocity;
            previousTime = now;

            if (Math.abs(velocity) <= STOPPED_VELOCITY) break;
        }
        drivetrain.stop();

        double deceleration = accelCount > 0 ? Math.abs(accelSum / accelCount) : 0.0;

        lastResult = String.format("%s -> Max velocity: %.2f in/s | Deceleration: %.2f in/s^2",
                axis, maxVelocity, deceleration);

        panels.addData(axis + " Max Velocity", maxVelocity);
        panels.addData(axis + " Deceleration", deceleration);
        panels.update();

        // Esperar a que suelten el boton para no repetir la prueba sin querer
        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) {
            idle();
        }
    }

    /** Velocidad relativa al robot: x = adelante, y = izquierda (in/s). */
    private double axisVelocity(boolean forward) {
        return forward ? localizer.twist().toVector2D().x() : localizer.twist().toVector2D().y();
    }
}
