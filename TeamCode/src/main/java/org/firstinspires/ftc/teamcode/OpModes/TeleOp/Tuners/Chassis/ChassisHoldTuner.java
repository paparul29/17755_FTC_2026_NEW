package org.firstinspires.ftc.teamcode.OpModes.TeleOp.Tuners.Chassis;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CerboUtil.Drawing;
import org.firstinspires.ftc.teamcode.CerboUtil.OpModeSetup;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * El robot se queda quieto en su posicion (follower.hold). Empujalo con la mano y mira como regresa.
 *
 * Tunea en vivo (Panels -> Configurables -> ForesightTunables):
 *   - STRAFE / FORWARD_TRANSLATIONAL_PRIMARY_KP (error >= TRANSLATIONAL_SWITCH_ERROR) y SECONDARY_KP (error chico)
 *   - HEADING_KP (giralo con la mano)
 * Debe regresar firme y sin temblar. Si tiembla/oscila: baja el KP. Si regresa flojo o se queda lejos: subelo.
 *
 * A = volver a fijar el punto de hold en la posicion actual del robot.
 */
@TeleOp(name = "Chassis Hold Tuner", group = "Chassis Tuners")
public class ChassisHoldTuner extends LinearOpMode {

    private static final Pose START = new Pose(72, 72, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        OpModeSetup.init(hardwareMap);

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(START);
        Drawing.init();
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        waitForStart();

        Pose holdPose = START;
        follower.hold(holdPose);

        while (opModeIsActive()) {
            if (gamepad1.a) {
                holdPose = follower.pose();
                follower.hold(holdPose);
            }

            follower.update();
            Pose pose = follower.pose();

            double xError = holdPose.x() - pose.x();
            double yError = holdPose.y() - pose.y();
            double headingErrorDeg = Math.toDegrees(angleWrap(holdPose.heading() - pose.heading()));

            telemetry.addLine("Empuja/gira el robot con la mano. A = hold aqui.");
            telemetry.addData("X Error (in)", xError);
            telemetry.addData("Y Error (in)", yError);
            telemetry.addData("Heading Error (deg)", headingErrorDeg);
            telemetry.update();

            panels.addData("X Error", xError);
            panels.addData("Y Error", yError);
            panels.addData("Heading Error", headingErrorDeg);
            panels.update();

            Drawing.drawDebug(follower);
        }
    }

    private static double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2 * Math.PI;
        while (radians <= -Math.PI) radians += 2 * Math.PI;
        return radians;
    }
}
