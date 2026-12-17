package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;

import lombok.Getter;
import lombok.Setter;

public class RobotState {
    private static RobotState instance = null;
    public static RobotState getInstance() {
        if (instance == null) instance = new RobotState();
        return instance;
    }

    @Getter @Setter
    private Pose pose = Pose.zero();

    @Getter @Setter
    private boolean isLauncherReady = false;

    @Getter @Setter
    private Vector2D vectorToHive;

}
