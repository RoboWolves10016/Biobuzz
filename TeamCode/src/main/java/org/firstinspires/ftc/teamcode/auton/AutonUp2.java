package org.firstinspires.ftc.teamcode.auton;

import static org.firstinspires.ftc.teamcode.Constants.kF;
import static org.firstinspires.ftc.teamcode.Constants.kP;
import static org.firstinspires.ftc.teamcode.Constants.kV;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.robowolves.wolfkit.Logged;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Spatula;

@Autonomous(name="UP 2 Tip", group="OCCRA")
public class AutonUp2 extends OldStateAuton {
    private final RobotState robotState = RobotState.getInstance();
    private MotorEx intake;
    private Gate gate;
    private Spatula spatula;
    private Launcher launcher;
    private Follower drivetrain;
    private Limelight limelight;
    int crossTime = 6;

    @Override
    public void init() {
        initTimers();
        drivetrain = Constants.create(hardwareMap);

        launcher = new Launcher(hardwareMap, telemetry);

        intake = new MotorEx(hardwareMap, "intake", Motor.GoBILDA.BARE);
        intake.setRunMode(Motor.RunMode.RawPower);
        intake.setInverted(true);

        gate = new Gate(hardwareMap, telemetry);

        spatula = new Spatula(hardwareMap, telemetry);

//        gateBobby = new ServoEx(hardwareMap, "Bobby");

//        spatula = new ServoEx(hardwareMap, "spatula");

        limelight = new Limelight(hardwareMap, telemetry);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Press A to increase garden leave time, B to decrease");
        telemetry.addData("Configured Garden Leave Time (s)", crossTime);
        if (gamepad1.aWasPressed()) ++crossTime;
        if (gamepad1.bWasPressed()) --crossTime;
    }

    @Override
    public void start() {
        drivetrain.setPose(AutonPaths.upStart);
        stateTimer.reset();
        autonTimer.reset();
//        spatula.set(kSpatulaUpPos);
    }

    @Override
    public void loop() {
        switch (state) {
            case 0:
                gate.close();
                launcher.preset();
                advanceState();
                break;
            case 1:
                if (robotState.isLauncherReady()) advanceState();
                break;
            case 2:
                gate.forceOpen();
                if (stateTimer.seconds() > 1) {
                    drivetrain.follow(AutonPaths.startToGardenMiddle);
                    launcher.idle();
                    intake.set(1.0);
                    gate.close();
                    advanceState();
                }
                break;
            case 3:
                if (!drivetrain.isBusy() || stateTimer.seconds() > 2) {
                    drivetrain.follow(AutonPaths.gardenMiddleToCorner);
                    advanceState();
                }
                break;
            case 4: // Drive to garden middle
                if (stateTimer.seconds() > 3) intake.set(0.0);
                if ((!drivetrain.isBusy() || stateTimer.seconds() > 3) && autonTimer.seconds() > crossTime) {
                    drivetrain.follow(AutonPaths.cornerMiddleCross);
                    launcher.preset();
                    advanceState();
                }
                break;
            case 5: // cross field and go to launch position
                if (stateTimer.seconds() > 1) intake.set(0.0);
                if (!drivetrain.isBusy()) {
                    gate.forceOpen();
                    intake.set(0);
                    advanceState();
                }
                break;
            case 6: // launch
                if (stateTimer.seconds() > 1) {
                    gate.close();
//                    drivetrain.follow(AutonPaths.farFlowerIntake);
                    drivetrain.follow(AutonPaths.farScoreToPark);
//                    spatula.set(kSpatulaDownPos);
                    intake.set(1.0);
                    launcher.idle();
                    advanceState();
                }
                break;
            case 7:
                if (!drivetrain.isBusy()) {
                    advanceState(20);
                }
                break;
//            case 7: // Drive until in flower
//                if (!drivetrain.isBusy()) {
//                    advanceState();
//                }
//                break;
//            case 8: // Wait to let pollen roll into robot
//                if (stateTimer.seconds() > 3) {
//                    drivetrain.follow(AutonPaths.farFlowerToScore);
//                    advanceState();
//                }
//                break;
//            case 9:
//                if (stateTimer.seconds() > 0.4) {
//                    spatula.set(kSpatulaUpPos);
//                }
//                break;
            case 20:
                stop();
                break;
        }

        drivetrain.update();
        robotState.setPose(drivetrain.pose());
        launcher.run();
        gate.run();
        spatula.run();
    }

}
