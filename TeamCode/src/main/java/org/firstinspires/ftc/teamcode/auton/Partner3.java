package org.firstinspires.ftc.teamcode.auton;

import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower1ToFlower2;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower1ToLeftLaunch;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower1Wiggle;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower2ToLeftLaunch;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower2ToPark;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower2ToRightLaunch;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.flower2Wiggle;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.gardenApproach;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.gardenToRightLaunch;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.gardenUnder;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.rightLaunchToPark;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.rightToFlower2;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.startToGarden;
import static org.firstinspires.ftc.teamcode.auton.Solo3Paths.underToFlower1;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Partner 3 Tip", group = "OCCRA")
public class Partner3 extends StateAuton {

//    private enum PreloadLocation {
//        LEFT, FRONT, NONE
//    }

//    private PreloadLocation preload = PreloadLocation.NONE;
//    private boolean requirePark = true;
    private Alliance alliance = Alliance.RED;
//    private double delay = 0.5;

    private AutonState PREPARE,
            FIRE_PRELOADS,
            BEGIN_GARDEN,
            INTAKE_GARDEN,
            GARDEN_TO_RIGHT,
            FIRE_GARDEN_RIGHT,

            RIGHT_SCORE_CROSS_FIELD,
            FIRE_GARDEN_LEFT,
            INTAKE_FLOWER_1,
            FLOWER_1_WIGGLE,
            PRE_FIRE_FLOWER_1,
            FIRE_FLOWER_1_LEFT,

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
                    launcher.auto();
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
                .timeout(2.5)
                .then(() -> GARDEN_TO_RIGHT);
//                .then(() -> waitState(delay).then(() -> CROSS_FIELD));

        GARDEN_TO_RIGHT = followPath(gardenToRightLaunch)
                .with(() -> intake.blip())
                .until(() -> autonTime() > 17.5)
                .periodic(() -> {
                    if (autonTime() > 15) {
                        intake.idle();
                        launcher.preset();
                    }
                })
                .then(() -> fire().then(() -> {
//                    if (limelight.seesRight(alliance))
                        return FIRE_GARDEN_RIGHT;
//                    return RIGHT_SCORE_CROSS_FIELD;
                }));

        FIRE_GARDEN_RIGHT = fire()
                .until(() -> stateTime() > 2)
                .then(() -> RIGHT_TO_FLOWER_2);

        RIGHT_TO_FLOWER_2 = followPath(rightToFlower2)
                .with(() -> {
                    intake.intake();
                    spatula.drop();
                })
                .then(() -> FLOWER_2_WIGGLE);

//        CROSS_FIELD = followPath(gardenUnder)
//                .periodic(() -> {
//                    if (stateTime() > 0.5) {
//                        intake.blip();
//                        spatula.drop();
//                    }
//                    if (stateTime() > 3.0) {
//                        spatula.lift();
//                        intake.idle();
//                    }
//                })
//                .with(() -> launcher.preset())
//                .then(() -> FIRE_GARDEN_LEFT);
//
//        FIRE_GARDEN_LEFT = fire()
////                .with(() -> intake.intake())
//                .then(() -> INTAKE_FLOWER_1);
//
//        INTAKE_FLOWER_1 = followPath(underToFlower1)
//                .with(() -> {
//                    spatula.drop();
//                    intake.intake();
//                })
//                .until(() -> stateTime() > 3)
//                .timeout(2)
//                .then(() -> FLOWER_1_WIGGLE);
//
//        FLOWER_1_WIGGLE = followPath(flower1Wiggle)
//                .timeout(1)
//                .then(() -> PRE_FIRE_FLOWER_1);
//
//        PRE_FIRE_FLOWER_1 = followPath(flower1ToLeftLaunch)
//                .with(() -> intake.blip())
//                .then(() -> FIRE_FLOWER_1_LEFT);
//
//        FIRE_FLOWER_1_LEFT = fire()
//                .until(() -> stateTime() > 1.5)
//                .then(() -> {
//                    switch (preload) {
//                        case LEFT: return INTAKE_LEFT_PRELOAD;
//                        case FRONT: return INTAKE_FRONT_PRELOAD;
//                        default: return FLOWER_1_TO_FLOWER_2;
//                    }
//                });
//
//        FLOWER_1_TO_FLOWER_2 = followPath(flower1ToFlower2)
//                .periodic(() -> {
//                    if (stateTime() > 0.3) {
//                        spatula.lift();
//                        intake.exhaust();
//                        launcher.poop();
//                    }
//                    if (stateTime() > 2.0) {
//                        spatula.drop();
//                        intake.intake();
//                        gate.forceOpen();
//                    }
//                    if (stateTime() > 2.5) gate.close();
//                })
//                .timeout(3.5)
//                .then(() -> FLOWER_2_WIGGLE);

        FLOWER_2_WIGGLE = followPath(flower2Wiggle)
                .until(() -> stateTime() > 2)
                .then(() -> {
//                    if (autonTime() > 15) return FLOWER_2_TO_PARK; // TODO TEMPORARY;
//                    if (limelight.didHiveTip(alliance)) return FLOWER_2_TO_RIGHT;
                    return FLOWER_2_TO_RIGHT;
                });

        FLOWER_2_TO_RIGHT = followPath(flower2ToRightLaunch)
                .with(() -> {
                    launcher.preset();
                    if (stateTime() > 0.75) spatula.lift();
                    gate.close();
                    intake.blip();
                })
                .then(() -> FLOWER_2_RIGHT_FIRE);

        FLOWER_2_RIGHT_FIRE = fire()
                .then(() -> RIGHT_TO_PARK);

        RIGHT_TO_PARK = followPath(rightLaunchToPark);


//        FLOWER_2_TO_RIGHT = followPath(flower2ToRightLaunch)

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
    protected Pose startPose() {
        return Solo3Paths.start;
    }

    @Override
    protected void settings() {
        telemetry.addData("Press B or X to select Alliance. Current", alliance);
//        telemetry.addData("Press A to cycle preload mode. Current", preload.toString());
//        telemetry.addData("Press Y to toggle require park. Current", requirePark);
//        telemetry.addData("Delay, use bumpers. Current", delay);

//        if (gamepad1.rightBumperWasPressed()) ++delay;
//        if (gamepad1.leftBumperWasPressed()) --delay;
//        delay = Math.min(Math.max(delay, 0), 10);

        if (gamepad1.bWasPressed()) alliance = Alliance.RED;
        if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;

//        if (gamepad1.yWasPressed()) requirePark = !requirePark;
//        if (gamepad1.aWasPressed()) {
//            switch (preload) {
//                case NONE:
//                    preload = PreloadLocation.LEFT;
//                    break;
//                case LEFT:
//                    preload = PreloadLocation.FRONT;
//                    break;
//                case FRONT:
//                    preload = PreloadLocation.NONE;
//                    break;
//            }
//        }
    }
}
