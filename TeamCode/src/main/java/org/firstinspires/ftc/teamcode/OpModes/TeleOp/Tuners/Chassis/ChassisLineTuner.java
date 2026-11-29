package org.firstinspires.ftc.teamcode.OpModes.TeleOp.Tuners.Chassis;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.CerboUtil.Drawing;
import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Va y viene en linea recta DISTANCE pulgadas (adelante o de lado), con pausa en cada extremo.
 *
 * Tunea (Panels -> Configurables -> ForesightTunables):
 *   - En vivo: COAST_KF, BRAKE_KF, *_TRANSLATIONAL_*_KP, HEADING_KP
 *   - Al reiniciar el OpMode: *_BRAKE_LINEAR / *_BRAKE_QUADRATIC, MAX_*_VELOCITY, *_DECELERATION
 * Mira "End Error": si se pasa del punto (signo contrario al movimiento) frena tarde -> sube el frenado.
 * Si se queda corto -> frena muy pronto -> bajalo.
 *
 * STRAFE = false -> adelante/atras (necesita DISTANCE libres al frente)
 * STRAFE = true  -> izquierda/derecha (necesita DISTANCE libres a la izquierda)
 */
@Configurable
@TeleOp(name = "Chassis Line Tuner", group = "Chassis Tuners")
public class ChassisLineTuner extends LinearOpMode {

    public static double DISTANCE = 48.0;
    public static boolean STRAFE = false;
    public static double PAUSE_MS = 1000;

    private static final Pose START = new Pose(72, 72, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        OpModeSetup.init(hardwareMap);

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(START);
        Drawing.init();
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        // Se lee al iniciar: si cambias STRAFE o DISTANCE, reinicia el OpMode
        Pose end = STRAFE
                ? new Pose(START.x(), START.y() + DISTANCE, START.heading())
                : new Pose(START.x() + DISTANCE, START.y(), START.heading());

        telemetry.addLine(STRAFE ? "Modo STRAFE (izquierda)" : "Modo FORWARD");
        telemetry.update();

        waitForStart();

        boolean goingOut = true;
        Pose target = end;
        follower.follow(Paths.line(START, end).constant(end));

        ElapsedTime pauseTimer = new ElapsedTime();
        boolean pausing = false;
        double lastEndError = 0;

        while (opModeIsActive()) {
            follower.update();
            Pose pose = follower.pose();

            if (!pausing && !follower.following()) {
                // Llego al final del path: medir el error y pausar
                lastEndError = STRAFE ? target.y() - pose.y() : target.x() - pose.x();
                pausing = true;
                pauseTimer.reset();
            }

            if (pausing && pauseTimer.milliseconds() >= PAUSE_MS) {
                pausing = false;
                Pose from = goingOut ? end : START;
                target = goingOut ? START : end;
                goingOut = !goingOut;
                follower.follow(Paths.line(from, target).constant(target));
            }

            double axisVelocity = STRAFE ? follower.velocity().vy : follower.velocity().vx;

            telemetry.addData("Going", goingOut ? "out" : "back");
            telemetry.addData("End Error (in)", lastEndError);
            telemetry.addData("Velocity (in/s)", axisVelocity);
            telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
            telemetry.update();

            panels.addData("End Error", lastEndError);
            panels.addData("Position", STRAFE ? pose.y() : pose.x());
            panels.addData("Target", STRAFE ? target.y() : target.x());
            panels.addData("Velocity", axisVelocity);
            panels.update();

            Drawing.drawDebug(follower);
        }
    }
}
