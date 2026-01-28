/*  myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(-55, -44, Math.toRadians(50)))
               // turn on shooter
                .setTangent(45)
                .splineToLinearHeading(new Pose2d(-33,-12, Math.toRadians(60)), Math.toRadians(45))
                        //turn on intake, plus open transfer
                .setTangent(0)
                .splineToLinearHeading(new Pose2d(-12,-26, Math.toRadians(270)), Math.toRadians(270))//first row pickup
                //close transfer
                .strafeToLinearHeading(new Vector2d(-12,-55), Math.toRadians(270))

                .setTangent(45)
                .splineToLinearHeading(new Pose2d(-0,-45, Math.toRadians(0)), Math.toRadians(90))// gate clear
                //intake off
                .strafeToLinearHeading(new Vector2d(0,-55), Math.toRadians(0)) //CLEAR
                .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(-33,-12, Math.toRadians(60)), Math.toRadians(180))//SECOND SHOT
                //intake on  plus transfer open
                .setTangent(0)
                .splineToLinearHeading(new Pose2d(12,-26, Math.toRadians(270)), Math.toRadians(270))//second row pickup
                //transfer close
                .strafeToLinearHeading(new Vector2d(12,-60), Math.toRadians(270))
                //intake off
                .setTangent(90)
                .splineToLinearHeading(new Pose2d(-33,-12, Math.toRadians(60)), Math.toRadians(180))//THIRD SHOT
                //intake on plus transfer open
                .setTangent(0)
                .splineToLinearHeading(new Pose2d(34,-26, Math.toRadians(270)), Math.toRadians(270)) //third row pickup
                //transfer close
                .strafeToLinearHeading(new Vector2d(34,-60  ), Math.toRadians(270))
                //intake off
                .setTangent(90)
                .splineToLinearHeading(new Pose2d(-33,-12, Math.toRadians(60)), Math.toRadians(180)) //FOURTH SHOT
                //intake on plus transfer open
                .strafeToLinearHeading(new Vector2d(-52,-16), Math.toRadians(90))
                //intake off transfer close shooter off
*/