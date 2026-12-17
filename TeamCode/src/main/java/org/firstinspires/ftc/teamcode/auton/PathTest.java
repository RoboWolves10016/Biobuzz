package org.firstinspires.ftc.teamcode.auton;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Spatula;

import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.*;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name="Test Path", group="OCCRA")
public class PathTest extends OldStateAuton {
    private Drivetrain drivetrain;
    private Intake intake;
    private Spatula spatula;
    private Launcher launcher;
    private Gate gate;

    private final Path path = underToFlower1;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap, telemetry);
        drivetrain.setPose(underToFlower1.get(0.0));

        intake = new Intake(hardwareMap, telemetry);

        spatula = new Spatula(hardwareMap, telemetry);

        launcher = new Launcher(hardwareMap, telemetry);

        gate = new Gate(hardwareMap, telemetry);
    }

    @Override
    public void start() {
        initTimers();
    }

    @Override
    public void loop() {
        switch (state) {
            case 0:
                if (stateTimer.seconds() > 1) {
                    spatula.drop();
                    drivetrain.followPath(underToFlower1);
                    intake.intake();
                    launcher.preset();
                    advanceState();
                }
                break;
            case 1:
                if (drivetrain.isDone() || stateTimer.seconds() > 3.5) {
                    intake.blip();
                    advanceState();
                }
                break;
            case 2:
                if (stateTimer.seconds() > 1) {
                    // wait for blip
                    gate.forceOpen();
                    advanceState();
                }
                break;
            case 3:
                if (stateTimer.seconds() > 0.5) {
                    gate.close();
                    advanceState();
                }
                break;
        }

        drivetrain.run();
        intake.run();
        spatula.run();


    }
}
