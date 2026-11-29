package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class Turret extends SubsystemBase {

    //Port 1
    private final DcMotorEx turretMotor;
    private final Telemetry telemetry;

    public static double kP = 0.1, //0.0045 anterior: //0.00775
                         kI = 0.7,//0.001, //0.042 anterior: //0.072
                         kIntegral_Zone = 4,//0.4, //0.3
                         kD = 0.0073, //0.00036
                         kD_Long_Turn = 0.005;//0.00057;//0.0; //0.00035

    // Potencia minima para vencer la friccion estatica, por direccion de giro (ver TEST_POWER)
    public static double kS_Positive = 0.03,   // al girar hacia angulos positivos
                         kS_Negative = 0.03;//0.02;   // al girar hacia angulos negativos

    // Banda muerta: con |error| menor a esto (grados) la potencia es 0 y no "caza" el setpoint
    public static double kTolerance = 0.3;

    public static double MAX_POWER = 0.7;

    // Potencia fija (sin PID) para encontrar kS con el tuner (DPAD derecha / izquierda)
    public static double TEST_POWER = 0.0;

    public static double setPoint = 0.0;

    private double lastPower = 0.0;

    // Por instancia: si fuera static, el setpoint y la integral se arrastrarian entre OpModes
    private final PIDController m_pidController;
    private boolean pidMode = false;
    private boolean longTurn = false;

    private final TelemetryManager panelsTelemetry;

    boolean noTurretOp;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry, boolean noTurretOp) {
        this.telemetry = telemetry;
        this.noTurretOp = noTurretOp;

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if(noTurretOp == true){
            m_pidController = new PIDController(0.05, 0.0, 0.0025);
            setTurretPosition(0.0);
        } else {
            m_pidController = new PIDController(kP, kI, kD);
        }


        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    public void setPower(double power){
        turretMotor.setPower(power);
    }

    public void stopTurret() {
        turretMotor.setPower(0.0);
        lastPower = 0.0;
        pidMode = false;
    }

    /**
     * Prueba de kS: aplica TEST_POWER sin PID. direction = +1 (angulos positivos) o -1.
     * Sube TEST_POWER poco a poco en Panels hasta que la torreta apenas empiece a moverse.
     */
    public void applyTestPower(int direction) {
        pidMode = false;
        lastPower = direction * TEST_POWER;
        turretMotor.setPower(lastPower);
    }

    public void setTurretPosition(double degrees) {
        pidMode = true;
        m_pidController.setSetPoint(degrees);
    }

    public double getTurretPosition(){
        return ticksToDegrees();
    }

    public double ticksToDegrees(){
        double motorTicksPerRev = 8192;
        int ticks = -turretMotor.getCurrentPosition();
        double gearRatio = 3.39;
        double ticksPerTurretRev = motorTicksPerRev * gearRatio;
        return ((ticks / ticksPerTurretRev) * 360);
    }

    //DEBUG
    public void setDebugTurretPos(){
        pidMode = true;
        m_pidController.setSetPoint(setPoint);
    }

    @Override
    public void periodic() {
        double currentDegrees = ticksToDegrees();
        double error = m_pidController.getSetPoint() - currentDegrees;

        // Giro largo: D mas fuerte (con histeresis 150 / 2 grados)
        if (Math.abs(error) > 40.0) {
            longTurn = true;
        } else if (Math.abs(error) < 2.0) {
            longTurn = false;
        }

        double currentD = longTurn ? kD_Long_Turn : kD;

        // I-zone: la I solo actua CERCA del setpoint (|error| < kIntegral_Zone).
        // Fuera de la zona o dentro de la banda muerta se apaga y se limpia lo acumulado.
        boolean inIZone = Math.abs(error) < kIntegral_Zone && Math.abs(error) > kTolerance;
        if (!inIZone) {
            m_pidController.clearTotalError();
        }
        m_pidController.setPID(kP, inIZone ? kI : 0.0, currentD);

        double pidOutput = m_pidController.calculate(currentDegrees);

        double power;
        if (Math.abs(error) <= kTolerance) {
            power = 0.0; // banda muerta
        } else {
            // kS en la direccion del error para vencer la friccion estatica
            power = pidOutput + (error > 0 ? kS_Positive : -kS_Negative);
        }
        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));

        if (pidMode) {
            lastPower = power;
            turretMotor.setPower(power);
        }

        telemetry.addData("Turret Angle", currentDegrees);
        //telemetry.addData("Turret Ticks", turretMotor.getCurrentPosition());
        telemetry.addData("Turret Error", error);
        telemetry.addData("Turret Izone", inIZone);

        panelsTelemetry.addData("Turret Angle", currentDegrees);
        panelsTelemetry.addData("Turret Setpoint", m_pidController.getSetPoint());
    }
}
