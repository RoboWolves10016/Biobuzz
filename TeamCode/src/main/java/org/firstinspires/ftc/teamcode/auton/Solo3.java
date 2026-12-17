package org.firstinspires.ftc.teamcode.auton;

import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Solo 3 Tip", group = "OCCRA")
public class Solo3 extends StateAuton {

    private enum PreloadLocation {
        LEFT, FRONT, NONE
    }

    private PreloadLocation preload = PreloadLocation.NONE;
    private boolean requirePark = true;
    private Alliance alliance = Alliance.BLUE;
    private double delay = 0.5;

    private AutonState PREPARE,
            FIRE_PRELOADS,
            BEGIN_GARDEN,
            INTAKE_GARDEN,
            CROSS_FIELD,
            FIRE_GARDEN_LEFT,
            INTAKE_FLOWER_1,
            FLOWER_1_WIGGLE,
            FLOWER_1_WIGGLE_2,
            PRE_FIRE_FLOWER_1,
            FIRE_FLOWER_1_LEFT,
            FIRE_FLOWER_2_LEFT,
            LEFT_LAUNCH_TO_PARK,

    // BEGIN BRANCH 1
            INTAKE_LEFT_PRELOAD,
            LEFT_PRELOAD_TO_RIGHT,
    // END BRANCH 1

    // BEGIN BRANCH 2
            INTAKE_FRONT_PRELOAD,
            FRONT_PRELOAD_TO_RIGHT,
    // END BRANCH 2
            FIRE_PRELOAD_2,
            RIGHT_TO_FLOWER_2,
    // BEGIN BRANCH 3
            FLOWER_1_TO_FLOWER_2,
            FLOWER_2_WIGGLE,
            FLOWER_2_TO_RIGHT,
            FLOWER_2_RIGHT_FIRE,
            FLOWER_2_TO_LEFT,
    // END BRANCH 3
            FLOWER_2_TO_PARK,
            FIRE_FLOWER_2_RIGHT,
            RIGHT_TO_PARK;

    @Override
    protected AutonState buildStates() {
        PREPARE = new AutonState()
                .begin(() -> {
                    intake.idle();
                    gate.close();
                    spatula.lift();
                    launcher.preset();
                })
//                .until(robotState::isLauncherReady)
                .timeout(SPIN_UP_TIMEOUT)
                .then(() -> FIRE_PRELOADS);

        FIRE_PRELOADS = fire().then(() -> BEGIN_GARDEN);

        BEGIN_GARDEN = followPath(startToGarden)
                .with(() -> launcher.idle())
                .then(() -> INTAKE_GARDEN);

        INTAKE_GARDEN = followPath(gardenApproach)
                .with(() -> intake.intake())
                .timeout(1.5)
                .then(() -> waitState(delay).then(() -> CROSS_FIELD));

        CROSS_FIELD = followPath(gardenUnder)
                .periodic(() -> {
                    if (stateTime() > 0.5) {
                        intake.blip();
                        spatula.drop();
                    }
                    if (stateTime() > 2.5) {
                        spatula.lift();
                        intake.idle();
                    }
                })
                .with(() -> launcher.preset())
                .then(() -> FIRE_GARDEN_LEFT);

        FIRE_GARDEN_LEFT = fire()
//                .with(() -> intake.intake())
                .with(() -> intake.exhaust())
                .then(() -> INTAKE_FLOWER_1);

        INTAKE_FLOWER_1 = followPath(underToFlower1)
                .periodic(() -> {
                    if (stateTime() > 0.5) spatula.drop();
                    if (stateTime() > 0.3)
                        intake.intake();

                })
                .until(() -> stateTime() > 3)
                .timeout(1.5)
                .then(() -> FLOWER_1_WIGGLE);

        FLOWER_1_WIGGLE = followPath(flower1Wiggle)
//                .timeout(1)
                .until(() -> stateTime() > 1.5)
                .then(() -> PRE_FIRE_FLOWER_1);

//        FLOWER_1_WIGGLE_2 = followPath(flower1Wiggle)
////                .timeout(1)
//                .until(() -> stateTime() > 2)
//                .then(() -> PRE_FIRE_FLOWER_1);


        PRE_FIRE_FLOWER_1 = followPath(flower1ToLeftLaunch)
                .with(() -> {
                    intake.blip();
                    launcher.setPresetRpm(3340);
                })
                .then(() -> FIRE_FLOWER_1_LEFT);

        FIRE_FLOWER_1_LEFT = fire()
                .with(() -> intake.blip())
                .until(() -> stateTime() > 2.5)
                .then(() -> {
                    switch (preload) {
                        case LEFT: return INTAKE_LEFT_PRELOAD;
                        case FRONT: return INTAKE_FRONT_PRELOAD;
                        default: return FLOWER_1_TO_FLOWER_2;
                    }
                });

        FLOWER_1_TO_FLOWER_2 = followPath(flower1ToFlower2)
                .periodic(() -> {
                    if (stateTime() > 0.3) {
                        spatula.lift();
                        intake.exhaust();
//                        launcher.poop();
                    }
                    if (stateTime() > 1) {
                        spatula.drop();
                        intake.intake();
//                        gate.forceOpen();
                    }
                    if (stateTime() > 1.5) gate.close();
                })
                .timeout(3.5)
                .then(() -> FLOWER_2_WIGGLE);

        FLOWER_2_WIGGLE = followPath(flower2Wiggle)
                .periodic(() -> gate.close())
                .until(() -> stateTime() > 2)
                .then(() -> {
                    if (limelight.didHiveTip(alliance))
                        return FLOWER_2_TO_RIGHT;
                    return FLOWER_2_TO_LEFT;
                });



        FLOWER_2_TO_PARK = followPath(flower2ToPark)
                .periodic(() -> {
                    if (stateTime() > 1) intake.blip();
                    if (stateTime() > 2) spatula.lift();
                    gate.close();
                })
                .until(() -> stateTime() > 4);

        FLOWER_2_TO_RIGHT = followPath(flower2ToRightLaunch)
                .periodic(() -> {
                    intake.blip();
                    launcher.preset();
                    gate.close();
//                    if (stateTime() > ) spatula.lift();
                })
                .then(() -> FLOWER_2_RIGHT_FIRE);

        FLOWER_2_RIGHT_FIRE = fire()
                .periodic(() -> spatula.lift())
                .then(() -> RIGHT_TO_PARK);

        RIGHT_TO_PARK = followPath(rightLaunchToPark)
                .with(() -> {
                    intake.intake();
                    spatula.lift();
                    launcher.idle();
                    gate.close();
                });

        FLOWER_2_TO_LEFT = followPath(flower2ToLeftLaunch)
                .with(() -> {
                    launcher.preset();
                    intake.blip();
                })
                .then(() -> FIRE_FLOWER_2_LEFT);

        FIRE_FLOWER_2_LEFT = fire()
                .then(() -> LEFT_LAUNCH_TO_PARK);

        LEFT_LAUNCH_TO_PARK = followPath(leftLaunchToPark)
                .with(() -> launcher.idle());



//
//        // Branch 1
//        INTAKE_LEFT_PRELOAD = followPath(leftLaunchToLeftPreload)
//                .with(() -> {
//                    intake.intake();
//                })
//                .then(() -> LEFT_PRELOAD_TO_RIGHT); // TODO: add logic for tip 2 insurance
//
//        LEFT_PRELOAD_TO_RIGHT = followPath(leftPreloadToRightLaunch)
//                .with(() -> intake.blip())
//                .then(() -> FIRE_PRELOAD_2);
//
//        // Branch 2
//        INTAKE_FRONT_PRELOAD = followPath(leftLaunchToFrontPreload)
//                .with(() -> intake.intake())
//                .then(() -> FRONT_PRELOAD_TO_RIGHT); // TODO: add logic for tip 2 insurance
//
//        FRONT_PRELOAD_TO_RIGHT = followPath(frontPreloadToRightLaunch)
//                .with(() -> intake.blip())
//                .then(() -> FIRE_PRELOAD_2);
//
//        FIRE_PRELOAD_2 = fire()
//                .with(() -> intake.stop())
//                .then(() -> RIGHT_TO_FLOWER_2);
//
//        RIGHT_TO_FLOWER_2 = followPath(rightLaunchToFlower2)
//                .with(() -> {
//                    intake.intake();
//                    spatula.drop();
//                })
//                .then(() -> FLOWER_2_TO_RIGHT);
//
//        // BRANCH 3
//        LEFT_TO_FLOWER_2 = followPath(leftLaunchToFlower2)
//                .with(() -> {
//                    intake.intake();
//                    spatula.drop();
//                })
//                .then(() -> {
//                    // TODO: add logic for second tip insurance
//                    if (autonTime() < 25) return FLOWER_2_TO_RIGHT;
//                    return FLOWER_2_TO_PARK;
//                });
//
//        // End branches
//
//        FLOWER_2_TO_RIGHT = followPath(flower2ToRightLaunch)
//                .with(() -> intake.blip())
//                .then(() -> {
//                    if (autonTime() < 25) {
//                        return FIRE_FLOWER_2_RIGHT;
//                    }
//                    return FLOWER_2_TO_PARK;
//                });
//        FLOWER_2_TO_PARK = followPath(flower2ToPark)
//                .with(() -> intake.blip()); // end
//
//        FIRE_FLOWER_2_RIGHT = fire()
//                .then(() -> RIGHT_TO_PARK);
//
//        RIGHT_TO_PARK = followPath(rightLaunchToPark)
//                .with(() -> intake.blip()); // end


        return PREPARE;
    }

    @Override
    public void stop() {
        super.stop();
        launcher.setPresetRpm(3260);
    }

    @Override
    protected Pose startPose() {
        return Solo3Paths.start;
    }

    @Override
    protected void settings() {
        telemetry.addData("Press B or X to select Alliance. Current", alliance);
        telemetry.addData("Press A to cycle preload mode. Current", preload.toString());
        telemetry.addData("Press Y to toggle require park. Current", requirePark);
        telemetry.addData("Delay, use bumpers. Current", delay);

        if (gamepad1.rightBumperWasPressed()) ++delay;
        if (gamepad1.leftBumperWasPressed()) --delay;
        delay = Math.min(Math.max(delay, 0), 10);

        if (gamepad1.bWasPressed()) alliance = Alliance.RED;
        if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;

        if (gamepad1.yWasPressed()) requirePark = !requirePark;
        if (gamepad1.aWasPressed()) {
            switch (preload) {
                case NONE:
                    preload = PreloadLocation.LEFT;
                    break;
                case LEFT:
                    preload = PreloadLocation.FRONT;
                    break;
                case FRONT:
                    preload = PreloadLocation.NONE;
                    break;
            }
        }
    }
}
