package org.firstinspires.ftc.teamcode.subsystems;

public abstract class Subsystem {

    public abstract void run();
    protected abstract void updateTelemetry();

    public abstract void stop();
}
