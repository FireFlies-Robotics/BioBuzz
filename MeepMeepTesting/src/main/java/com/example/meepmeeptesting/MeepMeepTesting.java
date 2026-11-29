    package com.example.meepmeeptesting;

    import com.acmerobotics.roadrunner.Pose2d;
    import com.acmerobotics.roadrunner.Rotation2d;
    import com.acmerobotics.roadrunner.Vector2d;
    import com.example.meepmeeptesting.Coordinates.Coordinates;
    import com.noahbres.meepmeep.MeepMeep;
    import com.noahbres.meepmeep.core.colorscheme.ColorScheme;
    import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
    import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

    import org.jetbrains.annotations.NotNull;

    import java.awt.Color;

    public class MeepMeepTesting {
        public static void main(String[] args) {
            MeepMeep meepMeep = new MeepMeep(670);

            RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                    // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                    .setConstraints(60, 60, 100*Math.toRadians(180), 10*Math.toRadians(180), 15)
                    .setColorScheme(new ColorScheme() {
                        @Override
                        public boolean isDark() {
                            return false;
                        }

                        @NotNull
                        @Override
                        public Color getBOT_BODY_COLOR() {
                            return Color.BLUE;
                        }

                        @NotNull
                        @Override
                        public Color getBOT_WHEEL_COLOR() {
                            return Color.WHITE;
                        }

                        @NotNull
                        @Override
                        public Color getBOT_DIRECTION_COLOR() {
                            return Color.GREEN;
                        }

                        @NotNull
                        @Override
                        public Color getAXIS_X_COLOR() {
                            return Color.CYAN;
                        }

                        @NotNull
                        @Override
                        public Color getAXIS_Y_COLOR() {
                            return Color.MAGENTA;
                        }

                        @Override
                        public double getAXIS_NORMAL_OPACITY() {
                            return 1;
                        }

                        @Override
                        public double getAXIS_HOVER_OPACITY() {
                            return 0.3;
                        }

                        @NotNull
                        @Override
                        public Color getTRAJECTORY_PATH_COLOR() {
                            return Color.YELLOW;
                        }

                        @NotNull
                        @Override
                        public Color getTRAJECTORY_TURN_COLOR() {
                            return Color.BLACK;
                        }

                        @NotNull
                        @Override
                        public Color getTRAJECTORY_MARKER_COLOR() {
                            return Color.PINK;
                        }

                        @NotNull
                        @Override
                        public Color getTRAJECTORY_SLIDER_BG() {
                            return Color.ORANGE;
                        }

                        @NotNull
                        @Override
                        public Color getTRAJECTORY_SLIDER_FG() {
                            return Color.DARK_GRAY;
                        }

                        @NotNull
                        @Override
                        public Color getTRAJECTORY_TEXT_COLOR() {
                            return Color.CYAN;
                        }

                        @NotNull
                        @Override
                        public Color getUI_MAIN_BG() {
                            return Color.DARK_GRAY;
                        }
                    })
                    .build();

            myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(-12, -61.2, Math.toRadians(90)))
    //                        .turn(2000*Math.PI)
                            .waitSeconds(2)
                            .splineToSplineHeading(Coordinates.startCollectingSidePollenPose, Coordinates.endCollectingSidePollen.heading)
                            .splineToConstantHeading(Coordinates.endCollectingSidePollen.position, Coordinates.endCollectingSidePollen.heading)
                            .strafeTo(Coordinates.startFlowerPollenStrafe)
                            .strafeTo(Coordinates.startFlowerPollenEscape)
                            .splineToSplineHeading(Coordinates.secondShootingPose, Coordinates.secondShootingHeading)
                            .waitSeconds(2)
                            .turnTo(Coordinates.parkingFlower.heading)
                            .splineToSplineHeading(Coordinates.parkingFlower, Coordinates.parkingFlower.heading)
                            .waitSeconds(2)
                            .splineToSplineHeading(Coordinates.secondShootingPose, Math.toRadians(270))
                            .waitSeconds(2)

                    .splineToLinearHeading(Coordinates.rightFlowerMid, Coordinates.rightFlowerMid.heading)

                    .splineToSplineHeading(Coordinates.rightFlower, Coordinates.rightFlower.heading)
                            .waitSeconds(2)
                            .splineToLinearHeading(Coordinates.lowerShootingPosition, Math.toRadians(270))
                            .waitSeconds(2)
                            .splineToSplineHeading(Coordinates.park, Coordinates.park.heading)

                    .build());
            meepMeep.setBackground(MeepMeep.Background.FIELD_CENTERSTAGE_JUICE_DARK)
                    .setDarkMode(true)
                    .setBackgroundAlpha(0.95f)
                    .addEntity(myBot)
                    .start();
        }
    }