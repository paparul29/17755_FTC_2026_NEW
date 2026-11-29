package org.firstinspires.ftc.teamcode.CerboUtil.AutoPaths;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class TestPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53.9518, 7.9972, 90);
    private final Pose path1 = poseFactory.of(17.7904, 70.3371, 90);
    private final Pose path1Control1 = poseFactory.of(29.2936, 24.6436, 0);
    private final Pose point2 = poseFactory.of(38.6603, 107.5973, 90);
    private final Pose point3 = poseFactory.of(47.7078, 127.8221, 90);
    private final Pose point4 = poseFactory.of(47.5285, 115.5586, 90);
    private final Pose point5 = poseFactory.of(58.7376, 127.6007, 170);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }
}
