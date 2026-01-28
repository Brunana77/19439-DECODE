package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 11.277330393188969)
                .build();

        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(62, 15, Math.toRadians(0)))
                //shoot far
                .strafeToLinearHeading(new Vector2d(54,15), Math.toRadians(-30)) //first shot
                //transfer open
                //intake far
                //wait 2sec
                //intake on
                //transfer close
                        .setTangent(180)
                .splineToLinearHeading(new Pose2d(40,21, Math.toRadians(-270)), Math.toRadians(90)) //first row pickup
                .strafeToLinearHeading(new Vector2d(40,50  ), Math.toRadians(-270))
                //intake off
                .strafeToLinearHeading(new Vector2d(54,15), Math.toRadians(-30)) // second shot
                //transfer open
                //intake far
                //2 sec delay
                //transfer close
                //intake on
                       .strafeToLinearHeading(new Vector2d(40,60), Math.toRadians(0)) //wall pickup
                        .strafeToLinearHeading(new Vector2d(60,60), Math.toRadians(0))
                //transfer open
                //intake far
                        .strafeToLinearHeading(new Vector2d(54, 15), Math.toRadians(-30)) //third shot
                .strafeToLinearHeading(new Vector2d(62,40), Math.toRadians(-90))
                //intake off
                //transfer close
                .build());

        meepMeep.setBackground(MeepMeep.Background.FIELD_DECODE_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}