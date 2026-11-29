package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.CerboUtil.Drawing;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

//@Config
public class MecanumDrive extends SubsystemBase {

    private final Follower m_follower;

    private final Telemetry tl;

    private final Pose startingPose = new Pose(7.76, 6.73, 0.0);

    //Refers to the north hive RED for testing
    private final Pose upperGoal = new Pose(57.5, 89.5);
    //Refers to the South Hive Red for testing
    private final Pose lowerGoal = new Pose(57.5, 54.5);//80.5);

    public MecanumDrive(HardwareMap hw, Telemetry tl) {
        m_follower = Constants.create(hw);
        this.tl = tl;

        //ftcDashboard = FtcDashboard.getInstance();

        //Empty Pose for robot initialization
        m_follower.setPose(startingPose);

        Drawing.init();
    }

    public Follower getFollower(){
        return m_follower;
    }

    public void resetHeading() {
        m_follower.setHeading(0.0);
    }

    public void setFieldOrientedDrive(double forward, double lateral, double turn) {
        DrivePowers powers =
                ManualDrive.fieldCentric(
                        forward,
                        lateral,
                        turn,
                        m_follower.pose().heading());
        m_follower.manual(powers);
    }

    public Pose getRobotPose() {
        return m_follower.pose();
    }

    public Vector getRobotVelocity() {
        return m_follower.velocity().toVector2D().toVector();
    }

    public Pose goalToTrack() {
        if (getRobotPose().y() < 72.0) {
            return lowerGoal;
        } else {
            return upperGoal;
        }
    }

    /*public double getANGLE_OFFSET() {
        if (getRobotPose().x() < 23) {
           return ANGLE_OFFSET = -4.0;
        } else {
          return  ANGLE_OFFSET = 0.0;
        }
    }*/

    public double distanceToTarget() {
        return Math.hypot(goalToTrack().x() - getRobotPose().x(),
                goalToTrack().y() - getRobotPose().y());
    }

    @Override
    public void periodic(){

        //getANGLE_OFFSET();

        m_follower.update();

        Drawing.drawDebug(m_follower);

        String poseStr =
                String.format(Locale.US, "Y: %.2f, X: %.2f, H: %.2f",
                        getRobotPose().x(),
                        getRobotPose().y(),
                        getRobotPose().heading());
        tl.addData("Robot Pose", poseStr);
        tl.addData("Distance To Taget", distanceToTarget());

        //tl.addData("Turret Offset", ANGLE_OFFSET);
    }
}
