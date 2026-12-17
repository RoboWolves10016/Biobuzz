package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.Constants.kAutoAimKD;
import static org.firstinspires.ftc.teamcode.Constants.kAutoAimKI;
import static org.firstinspires.ftc.teamcode.Constants.kAutoAimKP;
import static org.firstinspires.ftc.teamcode.Constants.kLeftCellPose;
import static org.firstinspires.ftc.teamcode.Constants.kRightCellPose;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.robowolves.wolfkit.WolfKit;
import com.seattlesolvers.solverslib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import lombok.Setter;

public class Drivetrain extends Subsystem {
    private final RobotState robotState;
    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private Follower follower;
    private final PIDController aimController = new PIDController(kAutoAimKP, kAutoAimKI, kAutoAimKD);

    private boolean auton = false;

    private boolean slowMode = false;
    @Setter private boolean autoAim = false;

    private enum State {
        FIELD_ORIENTED,
        ROBOT_ORIENTED
    }

    private State state = State.FIELD_ORIENTED;
    private double scalar = 1.0;
    private float forwardCommand = 0f;
    private float leftCommand = 0f;
    private float turnCommand = 0f;

    public Drivetrain(HardwareMap hwMap, Telemetry telemetry) {
        this.hardwareMap = hwMap;
        this.telemetry = telemetry;
        robotState = RobotState.getInstance();

        follower = Constants.createFused(hardwareMap);
    }

    @Override
    public void run() {
        aimController.setPID(
                WolfKit.tunable("autoAimKP", kAutoAimKP),
                WolfKit.tunable("autoAimKI", kAutoAimKI),
                WolfKit.tunable("autoAimKD", kAutoAimKD)
        );
        scalar = slowMode ? 0.6 : 1.0;

        Pose hiveCenter = follower.pose().y() > 72 ? kLeftCellPose : kRightCellPose;
        Vector2D vectorToHive = hiveCenter.minus(follower.pose()).toVector2D();

        // Account for shots with lower angle of incidence
        if (vectorToHive.x() > 30) vectorToHive = vectorToHive.plus(Vector2D.cartesian(6, 0));
        if (vectorToHive.x() < -30) vectorToHive = vectorToHive.plus(Vector2D.cartesian(-6, 0));

        // All teleop control logic
        if (!auton) {
            DrivePowers powers;
            // Field oriented and auto aim
            if (state == State.ROBOT_ORIENTED) {
                powers = new DrivePowers(
                        forwardCommand * scalar,
                        leftCommand * scalar,
                        turnCommand * scalar);
            } else {
                powers = ManualDrive.fieldCentric(
                        forwardCommand * scalar,
                        leftCommand * scalar,
                        turnCommand * scalar,
                        follower.pose().heading());
            }
            if (autoAim) {
                double headingError = vectorToHive.theta() - follower.pose().heading() + Math.PI;
                if (headingError > Math.PI) headingError -= 2 * Math.PI;
                if (headingError < -Math.PI) headingError += 2 * Math.PI;
                double turn = aimController.calculate(0, headingError);
                turn = Math.min(Math.max(turn, -0.7), 0.7);

                powers = new DrivePowers(
                        powers.forward(),
                        powers.strafe(),
                        turn);
            }
            follower.manual(powers);
        }

        // Update robot state variables
        robotState.setPose(follower.pose());
        robotState.setVectorToHive(vectorToHive);

        // Write to hardware
        follower.update();
        updateTelemetry();
    }

    @Override
    protected void updateTelemetry() {
        telemetry.addLine("------------DRIVETRAIN------------");
        telemetry.addData("Auton", auton);
        telemetry.addData("State", state);
    }

    @Override
    public void stop() {

    }

    public void followPath(Path path) {
        auton = true;
        follower.follow(path);
    }

    public boolean isDone() {
        return !follower.isBusy();
    }

    public void drive(float forward, float left, float turn) {
        auton = false;
        forwardCommand = forward;
        leftCommand = left;
        turnCommand = turn;
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public void robotOriented() {
        state = State.ROBOT_ORIENTED;
    }

    public void fieldOriented() {
        state = State.FIELD_ORIENTED;
    }

    public void toggleSlowMode() {
        slowMode = !slowMode;
    }

//    public void addVisionMeasurement()
}
