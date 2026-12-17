package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.robowolves.wolfkit.WolfKit;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.RobotState;

public class Gate extends Subsystem {
    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private final RobotState robotState;

    private ServoEx gate;
    private ServoEx topGate;
    private final ElapsedTime stateTimer;

    private enum State {
        CLOSED(Constants.kGateClosedPos, Constants.kTopGateOpenPos),
        AUTO(Constants.kGateOpenPos, Constants.kTopGateOpenPos),
        PRE_SINGLE(Constants.kGateClosedPos, Constants.kTopGateClosedPos),
        SINGLE(Constants.kGateOpenPos, Constants.kTopGateClosedPos),
        POST_SINGLE(Constants.kGateClosedPos, Constants.kTopGateClosedPos);

        public final double lowerPos;
        public final double upperPos;
        State(double lowerPos, double upperPos) {
            this.lowerPos = lowerPos;
            this.upperPos = upperPos;
        }
    }

    private State currentState = State.CLOSED;
    private State wantedState;
    private boolean singleRequested = false;
    private boolean lastSingleRequested = false;

    public Gate(HardwareMap hwMap, Telemetry telemetry) {
        this.hardwareMap = hwMap;
        this.telemetry = telemetry;
        robotState = RobotState.getInstance();
        stateTimer = new ElapsedTime();

        gate = new ServoEx(hardwareMap, "BottomGate");
        gate.setCachingTolerance(0.001);

        topGate = new ServoEx(hardwareMap, "TopGate");
    }

    @Override
    public void run() {
        // State transition logic
        boolean singleRisingEdge = singleRequested && !lastSingleRequested;
        lastSingleRequested = singleRequested;
        singleRequested = false;

        State nextState;
        double t = stateTimer.seconds();
        switch (currentState) {
            case PRE_SINGLE: // close upper gate to hold back balls 2-4
                nextState = t > WolfKit.tunable("GatePreSingleTime", 0.05) ? State.SINGLE : State.PRE_SINGLE;
                break;
            case SINGLE: // open lower gate to release ball 1
                nextState = t > WolfKit.tunable("GateSingleTime", 0.3) ? State.POST_SINGLE : State.SINGLE;
                break;
            case POST_SINGLE: // close lower gate before reopening upper
                nextState = t > WolfKit.tunable("GatePostSingleTime", 0.05) ? State.CLOSED : State.POST_SINGLE;
                break;
            default:
                if (currentState == State.AUTO && t < WolfKit.tunable("GateMinAutoTime", 1.0))
                    nextState = State.AUTO; // minimum auto time so short taps still empty the magazine
                else if (singleRisingEdge && currentState == State.CLOSED && robotState.isLauncherReady())
                    nextState = State.PRE_SINGLE;
                else if (wantedState == State.AUTO && (robotState.isLauncherReady() || currentState == State.AUTO))
                    nextState = State.AUTO;
                else nextState = State.CLOSED;
                break;
        }

        if (nextState != currentState) {
            stateTimer.reset();
            currentState = nextState;
        }

        // Hardware write
        if (WolfKit.tunable("UseGateOverride", false))
            gate.set(WolfKit.tunable("GateOverridePos", State.CLOSED.lowerPos));
        else gate.set(currentState.lowerPos);

        topGate.set(currentState.upperPos);

        updateTelemetry();
    }

    @Override
    protected void updateTelemetry() {
        telemetry.addLine("-------------GATE-------------");
        telemetry.addData("CurrentState", currentState);
        telemetry.addData("WantedState", wantedState);
    }

    @Override
    public void stop() {

    }

    public void open() {
        wantedState = State.AUTO;
    }

    public void forceOpen() {
        currentState = State.AUTO;
        wantedState = State.AUTO;
    }

    public void close() {
        wantedState = State.CLOSED;
    }

    /** Call every loop while single shot is requested; a rising edge starts one single-shot sequence. */
    public void single() {
        singleRequested = true;
    }
}
