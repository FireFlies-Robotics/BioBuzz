package com.example.meepmeeptesting.Coordinates;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

public class Coordinates {


    public static double startX = 12 ;
    public static double startOpenSideY = -61.2;
    public static double startOpenSideHeading = Math.toRadians(90);

    public static Pose2d park = new Pose2d(-66, 35, Math.toRadians(90));
    public static Pose2d startOpenSidePose = new Pose2d(-12, -61.2, Math.toRadians(90));

    public static Pose2d startCollectingSidePollenPose = new Pose2d(-15, -55, Math.toRadians(-180));
//    public static double startCollectingSidePollenTangent = Math.toRadians(180);
    public static Pose2d endCollectingSidePollen = new Pose2d (-50, -61.1, Math.toRadians(-180));
    public static Vector2d startFlowerPollenStrafe = new Vector2d(-61.1, -61.1);
    public static Vector2d startFlowerPollenEscape = new Vector2d(-58, -58);
    public static Pose2d secondShootingPose = new Pose2d(-25, 45, -Math.toRadians(70));
    public static double secondShootingHeading = Math.toRadians(55);
    public static Pose2d parkingFlower = new Pose2d(-24,57,Math.toRadians(90));


    public static Pose2d rightFlowerMid = new Pose2d(-40, 21, Math.toRadians(-90));

    public static Pose2d rightFlower = new Pose2d(-55, -22, Math.toRadians(-180));

    public static Pose2d lowerShootingPosition = new Pose2d(-25, -50, Math.toRadians(83));





}





