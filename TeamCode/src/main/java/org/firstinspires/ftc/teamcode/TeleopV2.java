package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.kCloseLeftZeroPose;
import static org.firstinspires.ftc.teamcode.Constants.kCloseRightZeroPose;
import static org.firstinspires.ftc.teamcode.Constants.kFarLeftZeroPose;
import static org.firstinspires.ftc.teamcode.Constants.kFarRightZeroPose;
import static org.firstinspires.ftc.teamcode.Constants.kSpatulaUpPos;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Spatula;

import java.util.List;

@TeleOp(name="Teleop V2", group="OCCRA")
public class TeleopV2 extends OpMode {
    RobotState robotState = RobotState.getInstance();
    private Drivetrain drivetrain;
    private Intake intake;
    private Launcher launcher;
    private Gate gate;
    private Spatula spatula;

    private List<LynxModule> hubs;

    @Override
    public void init() {
        // Read every motor encoder on a hub in one command per loop instead of one per call.
        // MANUAL means the cache holds until clearBulkCache(), which loop() does first thing.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        drivetrain = new Drivetrain(hardwareMap, telemetry);

        launcher = new Launcher(hardwareMap, telemetry);

        intake = new Intake(hardwareMap, telemetry);

        gate = new Gate(hardwareMap, telemetry);

        spatula = new Spatula(hardwareMap, telemetry);
    }

    @Override
    public void start() {
        drivetrain.setPose(robotState.getPose());
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // Intake control
        if (gamepad2.x) {
            intake.blip();
        } else if (gamepad2.left_trigger > 0.1) {
            intake.intake();
        } else if (gamepad2.left_bumper) {
            intake.exhaust();
        } else if (gamepad2.a) {
            intake.store();
        } else {
            intake.idle();
        }

        // Spatula control
        if (gamepad1.rightBumperWasPressed()) {
            spatula.toggle();
            drivetrain.toggleSlowMode();
        }

        // Launcher speed control
        if (gamepad2.yWasPressed()) launcher.preset();
//        if (gamepad2.yWasPressed()) launcher.auto();
        else if (gamepad2.bWasPressed()) launcher.idle();
        else if (gamepad2.backWasPressed()) launcher.poop();
        else if (gamepad2.backWasReleased()) launcher.idle();

        // Gate control
        if (gamepad2.right_trigger > 0.1 || gamepad2.back || gamepad1.right_trigger > 0.1) gate.open();
        else if (gamepad2.right_bumper) gate.single();
        else gate.close();

        // Drive control
        if (gamepad1.left_trigger_pressed) drivetrain.robotOriented();
        else drivetrain.fieldOriented();

        drivetrain.setAutoAim(gamepad1.left_bumper);

        drivetrain.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        // Odometry zeroing
        if (gamepad1.back) {
            Pose pose = robotState.getPose();
            Pose zeroPose = pose.x() < 72 ? (
                    pose.y() > 72 ? kCloseLeftZeroPose : kCloseRightZeroPose
            ) : (
                    pose.y() > 72 ? kFarLeftZeroPose : kFarRightZeroPose
            );
            drivetrain.setPose(zeroPose);
        }

        drivetrain.run();
        intake.run();
        launcher.run();
        gate.run();
        spatula.run();

    }

    @Override
    public void stop() {

    }
}
