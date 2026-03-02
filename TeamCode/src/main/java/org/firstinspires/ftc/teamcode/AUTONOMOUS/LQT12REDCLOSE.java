package org.firstinspires.ftc.teamcode.AUTONOMOUS;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointDrive;

@Config
@Autonomous(name = "LQT 12 Red Close", group = "Autonomous")

public class LQT12REDCLOSE extends LinearOpMode {

    public static class ShooterIntake {

        private final DcMotorEx flwL;
        private final DcMotorEx flwR;
        private final DcMotor intakeL;

        private final DcMotor intakeR;


        private final Servo brake;


        private final Servo leftTrans;
        private final Servo rightTrans;

        // PIDF
        // ================= PIDF =================
        public static double kP = 40;
        public static double kI = 0.01;
        public static double kD = 4;
        public static double kF = 14.5;

        // ================= Encoder =================
        public static double TICKS_PER_REV = 28;

        // ================= RPM Presets =================
        public static double farRPM   = 4400;
        public static double midRPM   = 3850;
        public static double closeRPM = 3700;


        private double targetRPM = 0;

        public ShooterIntake(HardwareMap hwMap) {
            flwL = hwMap.get(DcMotorEx.class, "flwL");
            flwR = hwMap.get(DcMotorEx.class, "flwR");
            intakeL = hwMap.get(DcMotor.class, "intake");
            intakeR = hwMap.get(DcMotor.class, "intakeR");
            leftTrans = hwMap.get(Servo.class, "left");
            rightTrans = hwMap.get(Servo.class, "right");
            brake = hwMap.get(Servo.class, "brake");   // <-- add this

            flwL.setDirection(DcMotorSimple.Direction.FORWARD);
            flwR.setDirection(DcMotorSimple.Direction.REVERSE);
            rightTrans.setDirection(Servo.Direction.REVERSE);

            intakeR.setDirection(DcMotorSimple.Direction.REVERSE);

            // match your LM3Shooter setup
            brake.setDirection(Servo.Direction.REVERSE);

            leftTrans.scaleRange(0.5, 1.0);
            rightTrans.scaleRange(0.5, 1.0);
        }



        // ------------------ Brake Actions ---------------------

        public class BrakeDown implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                brake.setPosition(1.0);   // same as brakedown()
                p.put("Brake", "DOWN");
                return false;
            }
        }

        public class BrakeUp implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                brake.setPosition(0.5);   // same as brakeup()
                p.put("Brake", "UP");
                return false;
            }
        }

        public Action brakeDown() { return new BrakeDown(); }
        public Action brakeUp()   { return new BrakeUp(); }



        private double rpmToTPS(double rpm) {
            return (rpm / 60.0) * TICKS_PER_REV;
        }

        // -------------------- Shooter Actions --------------------

        public class ShooterOn implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                flwL.setVelocityPIDFCoefficients(kP, kI, kD, kF);
                flwR.setVelocityPIDFCoefficients(kP, kI, kD, kF);

                double tps = rpmToTPS(targetRPM);
                flwL.setVelocity(tps);
                flwR.setVelocity(tps);

                p.put("Shooter Target RPM", targetRPM);
                p.put("L Vel", flwL.getVelocity());
                p.put("R Vel", flwR.getVelocity());

                return false;
            }
        }

        public Action farShot() {
            targetRPM = farRPM;
            return new ShooterOn();
        }

        public Action midShot() {
            targetRPM = midRPM;
            return new ShooterOn();
        }

        public Action closeShot() {
            targetRPM = closeRPM;
            return new ShooterOn();
        }

        public class ShooterOff implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                flwL.setPower(0);
                flwR.setPower(0);
                return false;
            }
        }

        public Action shooterOff() {
            return new ShooterOff();
        }


        // ------------------ Intake Actions ---------------------

        public class IntakeOn implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                intakeL.setPower(1.0);
                intakeR.setPower(1.0);
                return false;
            }
        }

        public Action intakeOn() { return new IntakeOn(); }


        public class IntakeClose implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                intakeL.setPower(.6);
                intakeR.setPower(.6);
                return false;
            }
        }

        public Action intakeClose() { return new IntakeClose(); }


        public class IntakeOff implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                intakeL.setPower(0);
                intakeR.setPower(0);
                return false;
            }
        }

        public Action intakeOff() { return new IntakeOff(); }


        // ------------------ Transfer Servo Actions ---------------------

        public class TransferSet implements Action {
            double pos;

            public TransferSet(double pos) { this.pos = pos; }

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                leftTrans.setPosition(pos);
                rightTrans.setPosition(pos);
                return false;
            }
        }

        public Action transferOpen()  { return new TransferSet(0.5); }
        public Action transferClose() { return new TransferSet(0.0); }


    }

    @Override
    public void runOpMode() {

        Pose2d startPose = new Pose2d(-55, 44, Math.toRadians(- 50));
        MecanumDrive drive = new PinpointDrive(hardwareMap, startPose);

        ShooterIntake shoot = new ShooterIntake(hardwareMap);

        // ---------------- INIT BLOCK ----------------
        Actions.runBlocking(
                new ParallelAction(
                        shoot.shooterOff(),
                        shoot.intakeOff(),
                        shoot.transferClose(),
                        shoot.brakeUp()
                )
        );

        waitForStart();
        if (isStopRequested()) return;


        // ================== AUTO ===================
        Actions.runBlocking(

                drive.actionBuilder (new Pose2d(-55,44,Math.toRadians(-50)))
                        .stopAndAdd(shoot.closeShot())  // turn on shooter
                        .setTangent(-45)
                        .splineToLinearHeading(new Pose2d(-15,10, Math.toRadians(-45)), Math.toRadians(-45))
                        .waitSeconds(.5)
                        .stopAndAdd(shoot.intakeClose())   //turn on intake, plus open transfer
                        .stopAndAdd(shoot.transferOpen())
                        .waitSeconds(.75)
                        .stopAndAdd(shoot.intakeOn())
                        .setTangent(-90)
                        .stopAndAdd(shoot.transferClose())   //close transfer
                        .splineToLinearHeading(new Pose2d(-10,25, Math.toRadians(-270)), Math.toRadians(-270))//first row pickup
                        .stopAndAdd(shoot.transferClose())   //close transfer
                        .strafeToLinearHeading(new Vector2d(-10,45), Math.toRadians(-270))
                        .setTangent(-90)
                        .splineToLinearHeading(new Pose2d(-2,35, Math.toRadians(0)), Math.toRadians(-180 ))// gate clear
                        .stopAndAdd(shoot.intakeOff())  //intake off
                        .strafeToLinearHeading(new Vector2d(-2,50), Math.toRadians(0)) //CLEAR
                        .setTangent(Math.toRadians(-90))
                        .splineToLinearHeading(new Pose2d(-15,10, Math.toRadians(-45)), Math.toRadians(-180))//SECOND SHOT
                        .stopAndAdd(shoot.intakeClose())
                        .stopAndAdd(shoot.transferOpen())//intake on  plus transfer open
                        .waitSeconds(.75)
                        .stopAndAdd(shoot.intakeOn())
                        .stopAndAdd(shoot.transferClose())
                        .setTangent(0)
                        .splineToLinearHeading(new Pose2d(14,25, Math.toRadians(-270)), Math.toRadians(-270))//second row pickup
                        .strafeToLinearHeading(new Vector2d(18,50), Math.toRadians(-270))
                        .stopAndAdd(shoot.intakeOff())    //intake off
                        .setTangent(-90)
                        .splineToLinearHeading(new Pose2d(-15,10, Math.toRadians(-45)), Math.toRadians(-180))//THIRD SHOT
                        .stopAndAdd(shoot.intakeClose())
                        .stopAndAdd(shoot.transferOpen())//intake on plus transfer open
                        .waitSeconds(.75)
                        .stopAndAdd(shoot.intakeOn())
                        .stopAndAdd(shoot.transferClose())
                        .setTangent(0)
                        .splineToLinearHeading(new Pose2d(40,25, Math.toRadians(-270)), Math.toRadians(-270)) //third row pickup
                        //transfer close
                        .strafeToLinearHeading(new Vector2d(40,50  ), Math.toRadians(-270))
                        .stopAndAdd(shoot.intakeOff())  //intake off
                        .setTangent(-90)
                        .splineToLinearHeading(new Pose2d(-15,10, Math.toRadians(-45)), Math.toRadians(-180)) //FOURTH SHOT
                        .stopAndAdd(shoot.intakeClose())
                        .stopAndAdd(shoot.transferOpen())//intake on plus transfer open
                        .waitSeconds(.75)
                        .stopAndAdd(shoot.intakeOn())
                        .strafeToLinearHeading(new Vector2d(-52,16), Math.toRadians(-90))
                        .stopAndAdd(shoot.intakeOff())
                        .stopAndAdd(shoot.transferClose())
                        .stopAndAdd(shoot.shooterOff())
                        .waitSeconds(30)
                        .strafeToLinearHeading(new Vector2d(-52.1,16.1), Math.toRadians(-90))//intake off transfer close shooter off


                        .build()
        );
    }
}
