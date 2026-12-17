package org.firstinspires.ftc.teamcode.auton;

import androidx.annotation.NonNull;

import org.firstinspires.ftc.robotcore.external.State;

import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import lombok.AccessLevel;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import lombok.experimental.Accessors;

@Setter
@Accessors(fluent = true, chain = true)
@RequiredArgsConstructor
public class AutonState {
    @Setter(AccessLevel.PACKAGE) private String name = "unnamed";
    private Runnable begin = () -> {};
    private Runnable periodic = () -> {};
    private Runnable end = () -> {};
    private double timeout = Double.POSITIVE_INFINITY;
    private BooleanSupplier until = () -> false; // instant state by default
    private Supplier<AutonState> then = () -> null; // null means auton is finished
    private Supplier<AutonState> onTimeout = null;

//    @Getter private PriorityQueue<TimedCallback> callbacks = new PriorityQueue<>(Comparator.comparing(TimedCallback::timestamp));


    // Used by StateAuton only
    void runBegin() {
        begin.run();
    }
    void runPeriodic() {
        periodic.run();
    }
    void runEnd() {
        end.run();
    }

    boolean isDone() {
        return until.getAsBoolean();
    }

    boolean timedOut(double seconds) {
        return seconds > timeout;
    }

    AutonState nextState(boolean timedOut) {
        if (timedOut && onTimeout != null) return onTimeout.get();
        return then.get();
    }

    @NonNull @Override
    public String toString() {
        return name;
    }

    protected AutonState with(Runnable action) {
        Runnable previous = begin;
        begin = () -> {
            previous.run();
            action.run();
        };
        return this;
    }

//    @Getter
//    @RequiredArgsConstructor
//    public static class TimedCallback {
//        private final double timestamp;
//        private final Runnable action;
//    }
}
