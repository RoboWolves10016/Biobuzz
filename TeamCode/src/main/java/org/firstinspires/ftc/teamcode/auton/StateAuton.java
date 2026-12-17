package org.firstinspires.ftc.teamcode.auton;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Spatula;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

public abstract class StateAuton extends OpMode {
    /** Build every state, link them with then(), and return the first state. */
    protected abstract AutonState buildStates();

    /** Where the robot starts on the field. */
    protected abstract Pose startPose();

    protected void settings() {}

    // =====================================================
    //  TUNING
    // =====================================================
    protected static final double FIRE_SECONDS = 1;
    protected static final double SPIN_UP_TIMEOUT = 1.5;

    // =====================================================
    //  HARDWARE REPRESENTATIONS
    // =====================================================

    protected RobotState robotState;
    protected Drivetrain drivetrain;
    protected Intake intake;
    protected Spatula spatula;
    protected Gate gate;
    protected Launcher launcher;
    protected Limelight limelight;

    // =====================================================
    //  STATE MACHINE TRACKING
    // =====================================================

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime autonTimer = new ElapsedTime();
    private final List<String> warnings = new ArrayList<>();
    private AutonState first;
    private AutonState current;
    
    protected double stateTime() {
        return stateTimer.seconds();
    }
    protected double autonTime() {
        return autonTimer.seconds();
    }

    // =====================================================
    //  STATE TEMPLATES
    // =====================================================

    protected AutonState followPath(Path path) {
        return new AutonState()
                .begin(() -> drivetrain.followPath(path))
                .until(() -> drivetrain.isDone());
    }

    protected AutonState fire() {
        return new AutonState()
                .begin(() -> gate.forceOpen())
                .end(() -> gate.close())
                .timeout(FIRE_SECONDS);
    }

    protected AutonState waitState(double waitTime) {
        return new AutonState()
                .timeout(waitTime);
    }

    protected AutonState waitFor(BooleanSupplier condition) {
        return new AutonState()
                .until(condition);
    }

    protected AutonState waitUntilTime(double matchSeconds) {
        return new AutonState()
                .until(() -> autonTime() > matchSeconds);
    }

    @Override
    public final void init() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        robotState = RobotState.getInstance();
        drivetrain = new Drivetrain(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);
        spatula = new Spatula(hardwareMap, telemetry);
        gate = new Gate(hardwareMap, telemetry);
        launcher = new Launcher(hardwareMap, telemetry);
        limelight = new Limelight(hardwareMap, telemetry);

        first = buildStates();
        nameStates();
        if (first == null) warnings.add("buildStates() returned no first state.");
    }

    @Override
    public final void init_loop() {
        for (String warning : warnings) telemetry.addLine("WARNING: " + warning);
        settings();
        telemetry.update();
    }

    @Override
    public final void start() {
        drivetrain.setPose(startPose());
        autonTimer.reset();
        enter(first);
    }

    private void enter(AutonState next) {
        current = next;
        stateTimer.reset();
        if (current != null) current.runBegin();
    }

    @Override
    public final void loop() {
        if (current != null) {
            boolean done = current.isDone();
//            AutonState.TimedCallback top = current.callbacks().peek();
//            if (top != null && stateTime() > top.timestamp()) {
//                top.action().run();
//
//            }

            current.runPeriodic();
            boolean timedOut = current.timedOut(stateTime());
            if (done || timedOut) {
//                current.callbacks().forEach(c -> c.action().run());
                current.runEnd();
                enter(current.nextState(timedOut));
            }
        }
        telemetry.addData("State", current == null ? "DONE" : current.toString());
        limelight.run();
        drivetrain.run();
        intake.run();
        spatula.run();
        gate.run();
        launcher.run();
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        spatula.lift();
        gate.close();
    }


    private void nameStates() {
        for (Field field : getClass().getDeclaredFields()) {
            if (field.getType() != AutonState.class) continue;
            try {
                field.setAccessible(true);
                AutonState state = (AutonState) field.get(this);
                if (state == null) {
                    telemetry.addLine("WARNING: " + field.getName() + " is declared but never built");
                } else {
                    state.name(field.getName());
                }
            } catch (IllegalAccessException e) {
                telemetry.addLine("Could not name " + field.getName());
            }
        }
    }

}
