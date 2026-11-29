package org.firstinspires.ftc.teamcode.CerboUtil;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.ArrayDeque;

/**
 * This is the Drawing class. It handles the drawing of stuff on Panels Dashboard, like the robot.
 *
 * @author Lazar - 19234
 * @version 1.1, 5/19/2025
 */
public class Drawing {
    public static final double ROBOT_RADIUS = 9; // woah

    // Medidas del chasis en pulgadas (ajustar a su robot). LENGTH = frente a atras, WIDTH = lado a lado.
    public static double ROBOT_LENGTH = 14.6875;
    public static double ROBOT_WIDTH = 12.6875;

    private static final int PATH_SAMPLES = 50;
    private static final int POSE_HISTORY_LENGTH = 100;
    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();
    
    private static final ArrayDeque<Pose> poseHistory = new ArrayDeque<>();

    // Style(relleno, color de linea, grosor de linea). Con grosor 0.0 las lineas casi no se ven.
    private static final Style robotLook = new Style(
            "", "#3F51B5", 0.75
    );
    private static final Style historyLook = new Style(
            "", "#4CAF50", 0.75
    );
    private static final Style currentRobotLook = new Style(
            "", "#FF9800", 1.0
    );

    /**
     * This prepares Panels Field for using Pedro Offsets
     */
    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        poseHistory.clear();
    }

    /**
     * This draws the current path, the closest point on it, the pose history and the robot.
     * This takes a Follower as an input, so an instance of the DashboardDrawingHandler class is not needed.
     *
     * @param follower Pedro Follower instance.
     */
    public static void drawDebug(Follower follower) {
        if (follower.following() && follower.currentPath() != null) {
            drawPath(follower.currentPath(), robotLook);
            drawRobot(follower.closestPose(), robotLook);
        }
        recordPose(follower.pose());
        drawPoseHistory(historyLook);
        drawRobot(follower.pose(), currentRobotLook);

        sendPacket();
    }

    /**
     * Dibuja el robot como un rectangulo rotado segun el heading (ROBOT_LENGTH x ROBOT_WIDTH),
     * con una flecha que marca el frente. Panels no rota rect() ni img(), por eso se dibuja con lineas.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }

        double halfLength = ROBOT_LENGTH / 2.0;
        double halfWidth = ROBOT_WIDTH / 2.0;

        // Esquinas en el marco del robot: frente-izq, frente-der, atras-der, atras-izq
        double[][] corners = {
                { halfLength,  halfWidth},
                { halfLength, -halfWidth},
                {-halfLength, -halfWidth},
                {-halfLength,  halfWidth}
        };

        double[][] fieldCorners = new double[4][];
        for (int i = 0; i < 4; i++) {
            fieldCorners[i] = toField(pose, corners[i][0], corners[i][1]);
        }

        panelsField.setStyle(style);

        // Contorno del chasis
        for (int i = 0; i < 4; i++) {
            double[] a = fieldCorners[i];
            double[] b = fieldCorners[(i + 1) % 4];
            panelsField.moveCursor(a[0], a[1]);
            panelsField.line(b[0], b[1]);
        }

        // Flecha de heading: del centro al frente, con dos "alas" en la punta
        double[] tip = toField(pose, halfLength, 0.0);
        double[] wingLeft = toField(pose, halfLength * 0.4, halfWidth * 0.5);
        double[] wingRight = toField(pose, halfLength * 0.4, -halfWidth * 0.5);

        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.line(tip[0], tip[1]);
        panelsField.moveCursor(wingLeft[0], wingLeft[1]);
        panelsField.line(tip[0], tip[1]);
        panelsField.moveCursor(wingRight[0], wingRight[1]);
        panelsField.line(tip[0], tip[1]);
    }

    /** Convierte un punto (adelante, izquierda) del marco del robot a coordenadas del campo. */
    private static double[] toField(Pose pose, double forward, double left) {
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        return new double[]{
                pose.x() + forward * cos - left * sin,
                pose.y() + forward * sin + left * cos
        };
    }

    /**
     * This draws a robot at a specified Pose. The heading is represented as a line.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    /**
     * This draws a Path with a specified look by sampling points along it.
     *
     * @param path  the Path to draw
     * @param style the parameters used to draw the Path with
     */
    public static void drawPath(Path path, Style style) {
        panelsField.setStyle(style);

        Pose previous = path.get(0);
        for (int i = 1; i <= PATH_SAMPLES; i++) {
            Pose current = path.get((double) i / PATH_SAMPLES);
            if (!Double.isNaN(previous.x()) && !Double.isNaN(current.x())) {
                panelsField.moveCursor(previous.x(), previous.y());
                panelsField.line(current.x(), current.y());
            }
            previous = current;
        }
    }

    /**
     * Adds a pose to the pose history drawn by {@link #drawPoseHistory(Style)}.
     *
     * @param pose the robot pose to record
     */
    public static void recordPose(Pose pose) {
        if (pose == null) return;
        poseHistory.addLast(pose);
        while (poseHistory.size() > POSE_HISTORY_LENGTH) {
            poseHistory.removeFirst();
        }
    }

    /**
     * This draws the pose history of the robot.
     *
     * @param style the parameters used to draw the pose history with
     */
    public static void drawPoseHistory(Style style) {
        panelsField.setStyle(style);

        Pose previous = null;
        for (Pose current : poseHistory) {
            if (previous != null) {
                panelsField.moveCursor(previous.x(), previous.y());
                panelsField.line(current.x(), current.y());
            }
            previous = current;
        }
    }

    /**
     * This draws the pose history of the robot.
     */
    public static void drawPoseHistory() {
        drawPoseHistory(historyLook);
    }

    /**
     * This tries to send the current packet to FTControl Panels.
     */
    public static void sendPacket() {
        panelsField.update();
    }
}
