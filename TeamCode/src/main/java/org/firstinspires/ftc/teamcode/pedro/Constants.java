package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.8535719143124079);
        c.yPodOffset.set(-7.914006991649238);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /**
     * Arma el ForesightConfig con los valores de {@link ForesightTunables} (editables en Panels).
     * Las ganancias usan Suppliers, asi que se leen cada ciclo y se pueden cambiar en vivo.
     * Lo demas se copia aqui, al crear el Follower (al iniciar cada test u OpMode).
     */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            Controller primaryTranslationalForward = Controller.proportional(() -> ForesightTunables.FORWARD_TRANSLATIONAL_PRIMARY_KP);
            Controller secondaryTranslationalForward = Controller.proportional(() -> ForesightTunables.FORWARD_TRANSLATIONAL_SECONDARY_KP);
            Controller primaryTranslationalLateral = Controller.proportional(() -> ForesightTunables.STRAFE_TRANSLATIONAL_PRIMARY_KP);
            Controller secondaryTranslationalLateral = Controller.proportional(() -> ForesightTunables.STRAFE_TRANSLATIONAL_SECONDARY_KP);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward)
                    .put(ForesightTunables.TRANSLATIONAL_SWITCH_ERROR, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral)
                    .put(ForesightTunables.TRANSLATIONAL_SWITCH_ERROR, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(() -> ForesightTunables.COAST_KF));
            c.brake.set(Controller.proportionalFeedforward(() -> ForesightTunables.BRAKE_KF));

            c.headingFeedback.set(Controller.proportional(() -> ForesightTunables.HEADING_KP));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(
                    ForesightTunables.HEADING_BRAKE_LINEAR, ForesightTunables.HEADING_BRAKE_QUADRATIC));

            c.linearBrakeCoefficients.set(Matrix.diag(
                    ForesightTunables.FORWARD_BRAKE_LINEAR, ForesightTunables.STRAFE_BRAKE_LINEAR));
            c.quadraticBrakeCoefficients.set(Matrix.diag(
                    ForesightTunables.FORWARD_BRAKE_QUADRATIC, ForesightTunables.STRAFE_BRAKE_QUADRATIC));

            c.maxAchievableForwardVelocity.set(ForesightTunables.MAX_FORWARD_VELOCITY);
            c.maxAchievableStrafeVelocity.set(ForesightTunables.MAX_STRAFE_VELOCITY);
            c.naturalForwardDeceleration.set(ForesightTunables.FORWARD_DECELERATION);
            c.naturalStrafeDeceleration.set(ForesightTunables.STRAFE_DECELERATION);
        });
    }

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig()));
    }
}