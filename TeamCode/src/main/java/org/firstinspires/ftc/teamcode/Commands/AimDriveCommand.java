package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.MecanumDrive;

import java.util.function.Supplier;

//@Configurable
public class AimDriveCommand extends CommandBase {

    public static double kP = 0.035,
                         kI = 0.0,
                         kD = 0.0035;

    public static double kS = 0.25;

    public static double TOLERANCE_DEG = 1.0;

    public static double MAX_TURN = 0.9;

    public static double HEADING_OFFSET_DEG = 0.0;

    private final MecanumDrive m_drive;
    private final Supplier<Double> forward, lateral;
    private final Telemetry tl;

    private final PIDController m_pidController = new PIDController(kP, kI, kD);

    public AimDriveCommand(MecanumDrive m_drive, Supplier<Double> forward, Supplier<Double> lateral,
                           Telemetry tl) {
        this.m_drive = m_drive;
        this.forward = forward;
        this.lateral = lateral;
        this.tl = tl;

        addRequirements(m_drive);
    }

    @Override
    public void initialize() {
        m_pidController.reset();
    }

    @Override
    public void execute() {
        Pose robot = m_drive.getRobotPose();
        Pose goal = m_drive.goalToTrack();

        double targetHeadingDeg = Math.toDegrees(Math.atan2(goal.y() - robot.y(), goal.x() - robot.x()))
                - HEADING_OFFSET_DEG;
        double robotHeadingDeg = Math.toDegrees(robot.heading());

        double errorDeg = angleWrap(targetHeadingDeg - robotHeadingDeg);

        m_pidController.setPID(kP, kI, kD);

        double turn;
        if (Math.abs(errorDeg) <= TOLERANCE_DEG) {
            turn = 0.0;
            m_pidController.reset();
        } else {
            turn = m_pidController.calculate(-errorDeg, 0.0) + Math.signum(errorDeg) * kS;
        }
        turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));

        m_drive.setFieldOrientedDrive(forward.get(), lateral.get(), turn);

        tl.addData("Aim Error (deg)", errorDeg);
        tl.addData("Aim Turn", turn);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Aim Target Heading", angleWrap(targetHeadingDeg));
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Aim Robot Heading", angleWrap(robotHeadingDeg));
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Aim Error", errorDeg);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    private static double angleWrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }
}
