package org.firstinspires.ftc.teamcode.CerboUtil;

//import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;

import org.firstinspires.ftc.teamcode.CerboUtil.Interpolation.InterpolatingDouble;
import org.firstinspires.ftc.teamcode.CerboUtil.Interpolation.InterpolatingTreeMap;

//@Config
public class ShotCalculator {
    private static ShotCalculator instance;

    public static final InterpolatingTreeMap<InterpolatingDouble, InterpolatingDouble> flywheelRPMMap = new InterpolatingTreeMap<>();
    public static final InterpolatingTreeMap<InterpolatingDouble, InterpolatingDouble> timeOfFlightMap = new InterpolatingTreeMap<>();


    public static double chainOffset = 0.0;
    // RPM extra cuando somos alianza roja (antes se sumaba a chainOffset en cada llamada y nunca se aplicaba)
    public static double redAllianceRPMOffset = 50.0;
    public static double offsetX = -3.5;
    public static double offsetY = 0;

    public static class ShootingParameters {
        public final boolean isValid;
        public final double targetFieldHeading;
        public final double flywheelRPM;
        public final double distanceToTarget;
        public final boolean isBlueAlliance;

        public ShootingParameters(boolean isValid, double targetFieldHeading, double flywheelRPM, double distanceToTarget, boolean isBlueAlliance) {
            this.isValid = isValid;
            this.targetFieldHeading = targetFieldHeading;
            this.flywheelRPM = flywheelRPM;
            this.distanceToTarget = distanceToTarget;
            this.isBlueAlliance = isBlueAlliance;
        }
    }

    static {
        flywheelRPMMap.put(new InterpolatingDouble(25.0), new InterpolatingDouble(3650 + chainOffset));
        flywheelRPMMap.put(new InterpolatingDouble(44.2), new InterpolatingDouble(3800 + chainOffset));
        flywheelRPMMap.put(new InterpolatingDouble(69.69), new InterpolatingDouble(4100 + chainOffset));
        flywheelRPMMap.put(new InterpolatingDouble(85.50), new InterpolatingDouble(5100 + chainOffset));
        //flywheelRPMMap.put(new InterpolatingDouble(161.86), new InterpolatingDouble(1950 + chainOffset));

        timeOfFlightMap.put(new InterpolatingDouble(0.0), new InterpolatingDouble(0.0));
        //timeOfFlightMap.put(new InterpolatingDouble(110.5), new InterpolatingDouble(0.717));
        //timeOfFlightMap.put(new InterpolatingDouble(145.73), new InterpolatingDouble(0.883));
        //timeOfFlightMap.put(new InterpolatingDouble(181.86), new InterpolatingDouble(0.983));
    }

    public static ShotCalculator getInstance() {
        if (instance == null) instance = new ShotCalculator();
        return instance;
    }

    public double getDistanceTo(Pose robotPose, Pose targetPos) {
        return Math.hypot(targetPos.x() - robotPose.x(), targetPos.y() - robotPose.y());
    }

    private double getDynamicOffsetY(double headingDeg) {
        // 1. Normalize the heading to be strictly between 0 and 360
        double normalizedHeading = headingDeg % 360.0;
        if (normalizedHeading < 0) normalizedHeading += 360.0;

        // 2. We can use a mirror logic if the robot behaves symmetrically
        // (e.g., 90 degrees left acts the same as 90 degrees right).
        // If 270 behaves differently than 90, you would add separate if-statements for > 180.

        // For now, let's just look at the 0-90 quadrant based on your data:
        double absHeading = normalizedHeading;
        if (absHeading > 180) absHeading = 360 - absHeading; // Mirrors 270 back to 90, 300 to 60, etc.

        // 3. Your manual rules
        if (absHeading <= 60.0) {
            return 5.0; // Flat at 5 until 60 degrees
        }
        else if (absHeading <= 75.0) {
            // It jumps from 5 to 10 between 60 and 75
            // You can hardcode this, or do a simple math map:
            double progress = (absHeading - 60.0) / (75.0 - 60.0); // 0.0 to 1.0
            return 5.0 + (progress * (10.0 - 5.0));
        }
        else if (absHeading <= 90.0) {
            // It jumps from 10 to 13 between 75 and 90
            double progress = (absHeading - 75.0) / (90.0 - 75.0); // 0.0 to 1.0
            return 10.0 + (progress * (13.0 - 10.0));
        }

        // Default fallback
        return 5.0;
    }

    public ShootingParameters calculate(Pose robotPose, Vector robotVel, Pose targetPos, boolean isBlueAlliance) {
        // heading en RADIANES para sin/cos y para el Pose; solo getDynamicOffsetY usa grados
        double heading = robotPose.heading();

        double dynamicOffsetY = getDynamicOffsetY(Math.toDegrees(heading));

        double globalOffsetX = (offsetX * Math.cos(heading)) - (dynamicOffsetY* Math.sin(heading));
        double globalOffsetY = (offsetX * Math.sin(heading)) + (dynamicOffsetY * Math.cos(heading));

        Pose turretPose = new Pose(
                robotPose.x() + globalOffsetX,
                robotPose.y() + globalOffsetY,
                heading
        );

        double currentDistance = getDistanceTo(turretPose, targetPos);
        double tof = timeOfFlightMap.getInterpolated(new InterpolatingDouble(currentDistance)).value;

        double virtualTargetX = targetPos.x() - (robotVel.toVector2D().x() * tof);
        double virtualTargetY = targetPos.y() - (robotVel.toVector2D().y() * tof);

        double lookaheadDistance = Math.hypot(virtualTargetX - turretPose.x(), virtualTargetY - turretPose.y());
        double fieldHeading = Math.atan2(virtualTargetY - turretPose.y(), virtualTargetX - turretPose.x());
        double rpm = flywheelRPMMap.getInterpolated(new InterpolatingDouble(lookaheadDistance)).value
                + (isBlueAlliance ? 0.0 : redAllianceRPMOffset);

        boolean valid = lookaheadDistance > 10.0 && lookaheadDistance < 200.0;

        return new ShootingParameters(valid, fieldHeading, rpm, lookaheadDistance, isBlueAlliance);
    }
}