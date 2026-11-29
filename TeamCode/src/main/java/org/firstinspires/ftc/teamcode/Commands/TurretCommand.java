package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.CerboUtil.ShotCalculator;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@Configurable
public class TurretCommand extends CommandBase {
    private final MecanumDrive m_drive;
    private final Turret m_turret;
    private final Telemetry tl;

    private static final double LOWER_BOUND = -129.5;
    private static final double UPPER_BOUND = 158.5;


    // Ajuste general en grados (en el sentido de la torreta), editable en vivo desde Panels
    // (Configurables -> TurretCommand). Se suma al offset por posicion de MecanumDrive.getANGLE_OFFSET().
    public static double ANGLE_OFFSET = 0.0;

    public TurretCommand(MecanumDrive m_drive, Turret m_turret, Telemetry tl) {
        this.m_drive = m_drive;
        this.m_turret = m_turret;
        this.tl = tl;


        addRequirements(m_turret);
    }

    @Override
    public void execute() {

        Pose realPose = m_drive.getRobotPose();

        Pose shiftedPose = new Pose(
                realPose.x(),
                realPose.y(),
                realPose.heading()
        );


        ShotCalculator.ShootingParameters params = ShotCalculator.getInstance().calculate(
                shiftedPose,
                m_drive.getRobotVelocity(),
                m_drive.goalToTrack(),   // antes: targetPoint
                true
        );

        double targetAngleFieldDegrees = Math.toDegrees(params.targetFieldHeading);

        double robotHeading = Math.toDegrees(m_drive.getRobotPose().heading());

        double rawRelativeTarget = targetAngleFieldDegrees - robotHeading;

        // Offset por posicion: se pide CADA ciclo para que cambie segun donde esta el robot
        //double positionOffset = m_drive.getANGLE_OFFSET();

        double finalSetpoint = angleWrap(-rawRelativeTarget + ANGLE_OFFSET); //+ positionOffset);

        if (finalSetpoint < LOWER_BOUND) {
            if (finalSetpoint + 360 <= UPPER_BOUND) {
                finalSetpoint += 360;
            }
        }

        else if (finalSetpoint > UPPER_BOUND) {
            if (finalSetpoint - 360 >= LOWER_BOUND) {
                finalSetpoint -= 360;
            }
        }

        double clampedSetpoint = Math.max(LOWER_BOUND,
                Math.min(UPPER_BOUND, finalSetpoint));

        m_turret.setTurretPosition(clampedSetpoint);
        //m_shooter.setRPM(params.flywheelRPM);

        // Distancia que usa la tabla de RPM: sirve para llenar flywheelRPMMap
        tl.addData("Compensated Distance", params.distanceToTarget);
        tl.addData("Interpolated RPM", params.flywheelRPM);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Compensated Distance", params.distanceToTarget);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Interpolated RPM", params.flywheelRPM);
        //tl.addData("DEBUG Setpoint Sent", clampedSetpoint);
    }

    @Override
    public boolean isFinished() {
        // Must be within angular tolerance AND almost not rotating
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        m_turret.stopTurret();
    }

    private double angleWrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }
}