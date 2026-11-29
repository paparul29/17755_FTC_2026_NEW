package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class Shooter extends SubsystemBase {

    //Port 2
    private final DcMotorEx shooterMotor;

    private final PIDFController m_pidfController;

    //Aggressive PID
    public static double kP = 0.0023,//0.016,
                         kI = 0.0,
                         kD = 0,//0.0,
                         kF = 0.000237;//0.00020;//0.0002545; //0.000185

    public static double setPoint = 2600;

    private static final double TICKS_PER_REV = 28.0;

    private double pidfOutput = 0.0;

    private double currentVelocityRPM = 0.0;

    private final VoltageSensor batteryVoltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage = 12.0;

    public static double kS = 0.0;

    private final Telemetry tl;
    private final TelemetryManager panelsTelemetry;

    double RPM_Threshold = 300;

    public Shooter(HardwareMap hw, Telemetry tl){
        shooterMotor = hw.get(DcMotorEx.class, "shooter");

        this.tl = tl;

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        m_pidfController = new PIDFController(kP, kI, kD, kF);

        batteryVoltageSensor = hw.voltageSensor.iterator().next();
        cachedVoltage = batteryVoltageSensor.getVoltage();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    public void stopShooter(){
        pidfOutput = 0.0;
        shooterMotor.setPower(0.0);
    }

    public void setDashboardShooterVelocity() {
        setInterpolatedShooterVelocity(setPoint);
    }

    public void setInterpolatedShooterVelocity(double interpolation) {
        m_pidfController.setSetPoint(interpolation);
        double rawOutput = m_pidfController.calculate(getShooterVelocity());

        if (interpolation > 0) {
            rawOutput += kS;
        }

        double voltageComp = (cachedVoltage > 6.0) ? (12.0 / cachedVoltage) : 1.0;
        double compensatedOutput = rawOutput * voltageComp;

        pidfOutput = Math.max(0.0, Math.min(1.0, compensatedOutput));

        shooterMotor.setPower(pidfOutput);
    }

    public double getShooterVelocity(){
        return currentVelocityRPM;
    }

    private double readShooterVelocity(){
        return (motorTicksToRPM(shooterMotor.getVelocity()));
    }

    public double motorTicksToRPM(double ticksPerSecond) {
        return (ticksPerSecond * 60.0) / TICKS_PER_REV;
    }

    public void setShooterPower(double power){
        shooterMotor.setPower(power);
    }

    public boolean isAtRPMs(double rpms){
        return Math.abs(getShooterVelocity() - rpms) <= RPM_Threshold;
    }

    @Override
    public void periodic(){
        currentVelocityRPM = readShooterVelocity();

        m_pidfController.setPIDF(kP, kI, kD, kF);

        tl.addData("Shooter Velocity", currentVelocityRPM);
        tl.addData("Shooter Setpoint", m_pidfController.getSetPoint());
        tl.addData("PIDF output", pidfOutput);

        panelsTelemetry.addData("Shooter Velocity", currentVelocityRPM);
        panelsTelemetry.addData("Shooter Setpoint", m_pidfController.getSetPoint());
    }
}
