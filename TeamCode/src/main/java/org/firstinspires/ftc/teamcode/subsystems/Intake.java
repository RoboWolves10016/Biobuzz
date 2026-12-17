package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake extends Subsystem {
    private final Telemetry telemetry;
    private MotorEx motor1;
    private MotorEx motor2;
    private ElapsedTime stateTimer;
    private ElapsedTime blipTimer;

    private static final double kOutTime = 0.1;
    private static final double kInTime = 0.2;
    private static final double kTransitionTime = 0.05;

    private enum State {
        IDLE(0.0),
        INTAKE(0.75),
        EXHAUST(-1.0),
        STORE(0.6),
        BLIP(Double.NaN);

        public final double motorPower;
        State(double power) {
            motorPower = power;
        }
    }

    private enum BlipState {
        PRE_IN(0.0, kTransitionTime),
        IN(1.0, kInTime),
        PRE_OUT(0.0, kTransitionTime),
        OUT(-0.7, kOutTime);
        public final double power;
        public final double time;
        BlipState(double pct, double time) {
            this.power = pct;
            this.time = time;
        }

        public BlipState next() {
            if (this == PRE_IN) return IN;
            if (this == IN) return PRE_OUT;
            if (this == PRE_OUT) return OUT;
            else return PRE_IN;
        }
    }

    private State currentState = State.IDLE;
    private State nextState = State.IDLE;

    private BlipState blipState = BlipState.OUT;

    public Intake(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // Configuration
        motor1 = new MotorEx(hwMap, "INT1");
        motor1.setRunMode(Motor.RunMode.RawPower);
        motor1.setInverted(false);
        motor1.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);

        motor2 = new MotorEx(hwMap, "INT2");
        motor2.setRunMode(Motor.RunMode.RawPower);
        motor2.setInverted(false);
        motor2.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        stateTimer = new ElapsedTime();
        blipTimer = new ElapsedTime();
    }

    @Override
    public void run() {

        if (currentState == State.BLIP) {
            motor1.set(blipState.power);
            motor2.set(blipState.power);
            if (blipTimer.seconds() > blipState.time) {
                blipState = blipState.next();
                blipTimer.reset();
            }
        } else {
            motor1.set(currentState.motorPower);
            motor2.set(currentState.motorPower);
        }

        if (nextState != currentState) {
            if (nextState == State.BLIP) { // begin blip
                blipTimer.reset();
                blipState = BlipState.OUT;
            }
            stateTimer.reset();
            currentState = nextState;
        }

        updateTelemetry();
    }

    @Override
    protected void updateTelemetry() {

    }

    @Override
    public void stop() {

    }

    public void intake() {
        nextState = State.INTAKE;
    }

    public void exhaust() {
        nextState = State.EXHAUST;
    }

    public void store() {
        nextState = State.STORE;
    }

    public void blip() {
        nextState = State.BLIP;
    }

    public void idle() {
        nextState = State.IDLE;
    }
}
