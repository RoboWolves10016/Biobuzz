package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Solo3Paths {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start = poseFactory.of(54.75, 10, 270);
    private static final Pose upStartOffWall = poseFactory.of(50, 15, 225);
    private static final Pose gardenMiddle = poseFactory.of(28, 8, 180);
    private static final Pose gardenCorner = poseFactory.of(10, 8, 180);
    private static final Pose crossFieldMidpoint = poseFactory.of(60, 27, 90);
    private static final Pose farScoreUnder = poseFactory.of(62, 132, 90);

    private static final Pose farPreFlower = poseFactory.of(54, 117, 90);
    private static final Pose farFlower = poseFactory.of(49.5, 126.75, 90);
    public static final Pose farFlowerWiggle = farFlower.plus(poseFactory.of(0, -2, 0));
    public static final Pose flower2 = poseFactory.of(16.5,50, 180);
    public static final Pose flower2WigglePose = flower2.plus(poseFactory.of(1.5,0,0));

    public static final Pose rightScore = poseFactory.of(35, 19, -121);

    public static Path startToGarden = path(
            line(start, upStartOffWall).linear(start, upStartOffWall),
            line(upStartOffWall, gardenMiddle).constant(gardenMiddle)
    );

    public static Path gardenApproach = line(gardenMiddle, gardenCorner)
            .linear(gardenMiddle, gardenCorner)
            .with(foresightConfig.maxVelocityConstraint.at(20.0));

    public static Path gardenUnder = path(
            line(gardenCorner, crossFieldMidpoint).heading(
                    Interpolator.piecewise()
                            .until(0.6, Interpolator.tangent.reverse())
                            .until(1.0, Interpolator.linear(Math.toRadians(-160), crossFieldMidpoint.heading()))),
            line(crossFieldMidpoint, farScoreUnder).tangent());






    public static final Path underToFlower1 = path(
            line(farScoreUnder, farPreFlower).linear(farScoreUnder, farPreFlower),
            line(farPreFlower, farFlower).linear(farPreFlower, farFlower)
                    .with(foresightConfig.maxVelocityConstraint.at(50.0))
//                    .with(foresightConfig.translationalDeviationTolerance.at(2.0))
    );

    public static final Path flower1Wiggle = path(
            line(farFlower, farFlowerWiggle)
                    .constant(farFlower),
            line(farFlowerWiggle, farFlower)
                    .constant(farFlower)
    );

//    public static final Path flower1ToLeftLaunch = line(
//            farFlower,
//            new Pose(53, 127)
//    ).linear(farFlower.heading(), Math.toRadians(100));

    public static final Path flower1ToLeftLaunch = path(
            line(farFlower, poseFactory.of(47, 120, 0)).constant(farFlower.heading()),
            line(poseFactory.of(47, 120, 0), poseFactory.of(38, 126,114))
                    .linear(farFlower.heading(),Math.toRadians(119))
    );
//
    // BRANCH 1: go to flower2
//    public static final Path leftLaunchToFlower2 = null;

    // BRANCH 2: go to leftPreload
//    public static final Path flower1ToLeftPreload = null;
//    public static final Path leftPreloadToRightLaunch = null;

//      BRANCH 3: go to frontPreload
//    public static final Path flower1ToFrontPreload = null;
//    public static final Path frontPreloadToRightLaunch = null;

//    // End branches


//    public static final Path flower1ToFlower2 = path(
//            line(
//                    poseFactory.of(53, 127, 100),
//                    poseFactory.of(40, 118, 80))
//                    .linear(Math.toRadians(104), Math.toRadians(80)),
//            line(
//                    poseFactory.of(40, 118, 80),
//                    poseFactory.of(32,53, 0))
//                    .reverseTangent(),
//            line(
//                    poseFactory.of(32, 53, 0),
//                    flower2)
//                    .constant(flower2.heading())
//                    .with(foresightConfig.maxVelocityConstraint.at(50.0))
//                    .with(foresightConfig.translationalDeviationTolerance.at(2.0))
//    );

    public static final Path flower1ToFlower2 = path(
            line(
                    poseFactory.of(40, 124, 114),
                    poseFactory.of(40, 118, 80))
                    .linear(Math.toRadians(104), Math.toRadians(80)),
            line(
                    poseFactory.of(40, 118, 80),
                    poseFactory.of(32,53, 0))
                    .reverseTangent(),
            line(
                    poseFactory.of(32, 46, 0),
                    flower2)
                    .constant(flower2.heading())
                    .with(foresightConfig.maxVelocityConstraint.at(50.0))
                    .with(foresightConfig.translationalDeviationTolerance.at(2.0))
    );

    public static final Path flower2Wiggle = path(
            line(flower2, flower2WigglePose)
                    .constant(flower2),
            line(flower2WigglePose, flower2)
                    .constant(flower2)
    );

    // BRANCH 1: escape
    public static final Path flower2ToPark = line(flower2, poseFactory.of(18, 90, 0)).reverseTangent();

    // BRANCH 2: score
    public static final Path flower2ToRightLaunch = path(
            line(flower2, poseFactory.of(28, 50, 0)).constant(flower2),
            line(poseFactory.of(28, 50, 0), rightScore).linear(flower2, rightScore)
    );

    public static final Path rightLaunchToPark = line(rightScore, poseFactory.of(17, 91, 0))
            .reverseTangent();
    public static final Path flower2ToLeftLaunch = path(
            line(
                    flower2,
                    flower2.plus(poseFactory.of(10,0,0)))
                    .constant(flower2),
            line(
                    flower2.plus(poseFactory.of(10,0,0)),
                    poseFactory.of(38, 126,114))
                    .heading(Interpolator.piecewise()
                            .until(0.7, Interpolator.tangent)
                            .until(1.0,Interpolator.constant(Math.toRadians(115)))
                    ));

    public static final Path leftLaunchToPark = path(
            line(
                    poseFactory.of(38, 126,114),
                    poseFactory.of(30, 92, 90))
                    .reverseTangent(),
            line(
                    poseFactory.of(30, 92, 90),
                    poseFactory.of(14, 92, 0))
                    .reverseTangent()
    ).reverseTangent();

    public static final Path gardenToRightLaunch = line(gardenCorner, rightScore)
            .linear(gardenCorner, rightScore);

    public static final Path rightToFlower2 = path(
            line(rightScore, poseFactory.of(37, 51, 0))
                    .linear(rightScore.heading(), Math.toRadians(180)),
            line(poseFactory.of(37, 51, 0), flower2)
                    .constant(flower2)
    );

//    public static final Path rightLaunchToPark = null;
}
