package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.Constants.kSpatulaDownPos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.robowolves.wolfkit.WolfKit;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.Teleop;

public class Spatula extends Subsystem {
    private final RobotState robotState;
    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private ServoEx servo;
    private double targetPos = State.UP.pos;

    private enum State {
        UP(Constants.kSpatulaUpPos),
        DOWN(Constants.kSpatulaDownPos);

        public final double pos;
        State(double pos) {
            this.pos = pos;
        }
    }

    private State state = State.UP;

    public Spatula(HardwareMap hwMap, Telemetry telemetry) {
        this.hardwareMap = hwMap;
        this.telemetry = telemetry;
        robotState = RobotState.getInstance();

        servo = new ServoEx(hardwareMap, "SPAT");
        servo.setCachingTolerance(0.001);
    }

    @Override
    public void run() {
        targetPos = state.pos;

        boolean spatulaOverride = WolfKit.tunable("SpatulaOverride", false);
        if (spatulaOverride) targetPos = WolfKit.tunable("SpatulaOverridePos", kSpatulaDownPos);

        servo.set(targetPos);

        updateTelemetry();
    }

    @Override
    protected void updateTelemetry() {
        telemetry.addLine("------------Spatula------------");
        telemetry.addData("State", state);
    }

    @Override
    public void stop() {

    }

    public void drop() {
        state = State.DOWN;
    }

    public void lift() {
        state = State.UP;
    }

    public void toggle() {
        if (state == State.DOWN) lift();
        else drop();
    }
}
