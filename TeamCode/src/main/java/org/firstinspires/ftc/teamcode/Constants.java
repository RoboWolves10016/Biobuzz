package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public class Constants {

    public static final double[] kDistances = new double[]{0, 50, 62.23, 84.7}; // INCHES
    public static final double[] kSpeeds = new double[]{3300, 3300, 3525, 3950}; // RPM

    public static final double kF = 0.04;
    public static final double kP = 0.0007;
    public static final double kV = 0.000218;
    public static final double kTopGateOpenPos = 0.29;
    public static final double kTopGateClosedPos = 0.36;
    public static final double kGateOpenPos = 0.87;
    public static final double kGateClosedPos = 0.63;

    public static final double kSpatulaUpPos = 0.024;
    public static final double kSpatulaDownPos = 0.437;

    // Limelight lens position from the robot's centre, for Apiary. Placeholders: measure these.
    public static final double cameraForward = -2;   // inches
    public static final double cameraLeft = 0.5;      // inches
    public static final double cameraUp = 13.75;       // inches above the floor
    public static final double cameraTiltUp = 30.0;   // degrees up from level

    public static final Pose kRightCellPose = new Pose(57.5, 54);
    public static final Pose kLeftCellPose = new Pose(57.5, 144 - 54);

    public static final Pose kCloseLeftZeroPose = new Pose(10.125, 144-7.87, Math.PI);
    public static final Pose kCloseRightZeroPose = new Pose(10.125, 7.87, Math.PI);
    public static final Pose kFarLeftZeroPose = new Pose(144-7.875, 144-7.87, Math.PI);
    public static final Pose kFarRightZeroPose = new Pose(144-7.875, 7.87, Math.PI);

    public static final double kAutoAimKP = 1.0;
    public static final double kAutoAimKI = 0.01;
    public static final double kAutoAimKD = 0.2;

}
