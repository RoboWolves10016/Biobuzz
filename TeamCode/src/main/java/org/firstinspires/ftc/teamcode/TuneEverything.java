package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.kF;
import static org.firstinspires.ftc.teamcode.Constants.kP;
import static org.firstinspires.ftc.teamcode.Constants.kV;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.robowolves.wolfkit.Logged;
import com.robowolves.wolfkit.WolfKit;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name="Everything Test")
public class TuneEverything extends OpMode {
    MotorEx launcher1;
    MotorEx launcher2;
    MotorEx intake1;
    MotorEx intake2;
    Follower follower;
    ServoEx spatula;
    @Logged double intakePower = 0;

    @Logged double spatulaPos = 0.5;
    @Logged double targetRpm = 0;

    @Logged double rpm2 = 0;

    @Logged double kF = 0.05;
    @Logged double kV = 0.000215;

    @Logged double kP = 0.005;

//    private final PIDController speedController = new PIDController(kP, 0, 0);

    @Override
    public void init() {
        launcher1 = new MotorEx(hardwareMap,"FS", Motor.GoBILDA.BARE);
        launcher1.setRunMode(Motor.RunMode.RawPower);
        launcher1.setInverted(true);

        launcher2 = new MotorEx(hardwareMap, "BS", Motor.GoBILDA.BARE);
        launcher2.setRunMode(Motor.RunMode.RawPower);
        launcher2.setInverted(false);

        intake1 = new MotorEx(hardwareMap, "INT1", Motor.GoBILDA.BARE);
        intake1.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        intake1.setCachingTolerance(0.01);
        intake1.setInverted(false);

        intake2 = new MotorEx(hardwareMap, "INT2", Motor.GoBILDA.BARE);
        intake2.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        intake2.setCachingTolerance(0.01);
        intake2.setInverted(false);

        follower = Constants.createFused(hardwareMap);

        spatula = new ServoEx(hardwareMap, "SPAT");
        spatula.setCachingTolerance(0.001);
    }

    @Override
    public void loop() {
        targetRpm = WolfKit.tunable("TargetRPM", 0);
        kV = WolfKit.tunable("kV", 0.00019);
        kP = WolfKit.tunable("kP", 0.002);
        kF = WolfKit.tunable("kF", 0.13);

        if (gamepad1.rightBumperWasPressed()) targetRpm = targetRpm + 100;
        if (gamepad1.leftBumperWasPressed()) targetRpm = targetRpm - 100;

        rpm2 = (launcher2.getCorrectedVelocity() / 28) * 60 * 0.75;

        double power = kV * targetRpm;
        double error = targetRpm - rpm2;
        power += kP * error;
        power += kF * Math.signum(targetRpm);

        // Write to hardware
        launcher1.set(power);
        launcher2.set(power);

        telemetry.addData("Target Speed", targetRpm);
        telemetry.addData("RPM", rpm2);

        intakePower = WolfKit.tunable("IntakePower", 0);

        intake1.set(intakePower);
        intake2.set(intakePower);

        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();

        spatulaPos = WolfKit.tunable("SpatulaPos", 0.5);

//        spatula.set(spatulaPos);
    }
}
