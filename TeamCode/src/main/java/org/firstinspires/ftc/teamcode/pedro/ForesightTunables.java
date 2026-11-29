package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Valores de Foresight editables desde Panels (Configurables -> ForesightTunables).
 *
 * EN VIVO (se leen cada ciclo, aplican al instante, incluso a mitad de un test):
 *   ganancias de translational, coast, brake y heading (los *KP / *KF).
 *
 * AL INICIAR EL SIGUIENTE TEST / OPMODE (se copian al crear el Follower):
 *   TRANSLATIONAL_SWITCH_ERROR, coeficientes de frenado, velocidades maximas y deceleraciones.
 *
 * Lo que cambies en Panels se pierde al reiniciar la app: cuando encuentres buenos valores,
 * escribelos aqui como valor por defecto.
 */
@Configurable
public class ForesightTunables {

    // ---------- Translational (P por tramos: PRIMARY si |error| >= SWITCH, SECONDARY si es menor) ----------
    public static double FORWARD_TRANSLATIONAL_PRIMARY_KP = 0.5848046294798359;
    public static double FORWARD_TRANSLATIONAL_SECONDARY_KP = 0.2160696843253066;
    public static double STRAFE_TRANSLATIONAL_PRIMARY_KP = 0.9600244646;
    public static double STRAFE_TRANSLATIONAL_SECONDARY_KP = 0.9; //0.0441689775
    /** Error (pulgadas) donde cambia de SECONDARY a PRIMARY. Aplica al iniciar el siguiente test. */
    public static double TRANSLATIONAL_SWITCH_ERROR = 2.5;

    // ---------- Drive (feedforward proporcional) ----------
    public static double COAST_KF = 0.019700231035180458;
    public static double BRAKE_KF = 0.01674519637990339;

    // ---------- Heading ----------
    public static double HEADING_KP = 22.3731196124;
    public static double HEADING_BRAKE_LINEAR = 0.030440276248999098;
    public static double HEADING_BRAKE_QUADRATIC = 0.011125615011915745;

    // ---------- Frenado (forward, strafe) ----------
    public static double FORWARD_BRAKE_LINEAR = 0.044654061734924214;
    public static double STRAFE_BRAKE_LINEAR = 0.0028659915200963293;
    public static double FORWARD_BRAKE_QUADRATIC = 0.0026070763719513207;
    public static double STRAFE_BRAKE_QUADRATIC = 0.0029921574322948463;

    // ---------- Limites fisicos ----------
    public static double MAX_FORWARD_VELOCITY = 72.47811894554877;
    public static double MAX_STRAFE_VELOCITY = 50.10183318545846;
    public static double FORWARD_DECELERATION = 81.98949402593162;
    public static double STRAFE_DECELERATION = 133.62716702957988;
}
