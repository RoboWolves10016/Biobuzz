package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.Constants.kF;
import static org.firstinspires.ftc.teamcode.Constants.kP;
import static org.firstinspires.ftc.teamcode.Constants.kV;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.robowolves.wolfkit.WolfKit;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.util.Interpolation;

import lombok.Setter;

public class Launcher extends Subsystem{
    private final RobotState robotState;
    private final Telemetry telemetry;
    private MotorEx motor1;
    private MotorEx motor2;

    private double targetRpm = 0d;
    private double currentRpm = 0d;
    @Setter private double presetRpm = 3260;

    private enum State {
        IDLE(2000),
        POOP(1800),
        PRESET(3260),
        AUTO(Double.NaN);
        public final double rpm;
        State(double rpm) {
            this.rpm = rpm;
        }
    }

    private State currentState = State.IDLE;

    public Launcher(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        robotState = RobotState.getInstance();

        motor1 = new MotorEx(hwMap, "BS", Motor.GoBILDA.BARE);
        motor1.setRunMode(Motor.RunMode.RawPower);
        motor1.setInverted(false);

        motor2 = new MotorEx(hwMap, "FS", Motor.GoBILDA.BARE);
        motor2.setRunMode(Motor.RunMode.RawPower);
        motor2.setInverted(true);
    }

    @Override
    public void run() {
        targetRpm = currentState.rpm;
        if (currentState == State.AUTO)
            targetRpm = Interpolation.interpolate(
                    Constants.kDistances,
                    Constants.kSpeeds,
                    robotState.getVectorToHive().magnitude());

        if (currentState == State.PRESET) targetRpm = presetRpm;

        WolfKit.log("Launcher/DistanceToHive",robotState.getVectorToHive().magnitude());

        // Manual overrides for testing
        boolean launcherOverride = WolfKit.tunable("LauncherOverride", false);
        if (launcherOverride) targetRpm = WolfKit.tunable("TargetRPM", 0);

        currentRpm = (motor1.getCorrectedVelocity() / 28) * 60 * 0.75;


        WolfKit.log("CurrentRPM", currentRpm);
        WolfKit.log("RPM", currentRpm);

        double power = kV * targetRpm;
        double error = targetRpm - currentRpm;
        power += kP * error;
        power += kF * Math.signum(targetRpm);

        // Write to hardware
        motor1.set(power);
        motor2.set(power);

        // Update robot state variable
        robotState.setLauncherReady(currentState != State.IDLE && Math.abs(currentRpm - targetRpm) < 50);

        updateTelemetry();
    }

    @Override
    protected void updateTelemetry() {
        telemetry.addLine("-------------LAUNCHER-------------");
        telemetry.addData("CurrentState", currentState);
        telemetry.addData("TargetRPM", targetRpm);
        telemetry.addData("CurrentRPM", currentRpm);
    }

    @Override
    public void stop() {

    }

    public void idle() {
        currentState = State.IDLE;
    }
    public void poop() {
        currentState = State.POOP;
    }

    public void preset() {
        currentState = State.PRESET;
    }

    public void auto() {
        currentState = State.AUTO;
    }
}
