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
@Autonomous(name = "STATES 12 Red Far CYCLE", group = "Autonomous")

public class STATES12REDFARCYCLE extends LinearOpMode {

    public static class ShooterIntake {

        private final DcMotorEx flwL;
        private final DcMotorEx flwR;
        private final DcMotor intakeL;

        private final DcMotor intakeR;

        private final Servo leftTrans;
        private final Servo rightTrans;

        private final Servo brake;


        // PIDF
        // ================= PIDF =================
        public static double kP = 35;
        public static double kI = 0.01;
        public static double kD = 4;
        public static double kF = 13.5;

        // ================= Encoder =================
        public static double TICKS_PER_REV = 28;

        // ================= RPM Presets =================
        public static double farRPM   = 4300  ;
        public static double midRPM   = 3850;
        public static double closeRPM = 3200;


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

            intakeL.setDirection(DcMotorSimple.Direction.FORWARD);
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

        public Action intakeFar() { return new IntakeFar(); }

        public class IntakeFar implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                intakeL.setPower(.5);
                intakeR.setPower(.5);
                return false;
            }
        }

        public Action intakeOn() { return new IntakeOn(); }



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

        Pose2d startPose = new Pose2d(62, 15, Math.toRadians(0));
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

                drive.actionBuilder (new Pose2d(62,15,Math.toRadians(0)))
                        .stopAndAdd(shoot.farShot())  //shoot far
                        .strafeToLinearHeading(new Vector2d(54,20), Math.toRadians(-25)) //first shot
                        .stopAndAdd(shoot.transferOpen())   //transfer open
                        .stopAndAdd(shoot.intakeFar())   //intake far
                        .waitSeconds(.5)    //wait 2sec
                        .stopAndAdd(shoot.intakeOn())     //intake on
                        .stopAndAdd(shoot.transferClose())    //transfer close
                        .strafeToLinearHeading(new Vector2d(12,25), Math.toRadians(-270))
                        .strafeToLinearHeading(new Vector2d(12,70), Math.toRadians(-270))
                        .strafeToLinearHeading(new Vector2d(12,50), Math.toRadians(-270))
                        .stopAndAdd(shoot.intakeOff())   //intake off
                        .strafeToLinearHeading(new Vector2d(54,20), Math.toRadians(-25)) // second shot
                        .stopAndAdd(shoot.transferOpen())    //transfer open
                        .stopAndAdd(shoot.intakeFar())     //intake far
                        .waitSeconds(.5)      //2 sec delay
                        .stopAndAdd(shoot.transferClose())     //transfer close
                        .stopAndAdd(shoot.intakeOn())
                        .strafeToLinearHeading(new Vector2d(38,21), Math.toRadians(-270)) //first row pickup
                        .strafeToLinearHeading(new Vector2d(38,60  ), Math.toRadians(-270))
                        .stopAndAdd(shoot.intakeOff())   //intake off
                        .strafeToLinearHeading(new Vector2d(54,20), Math.toRadians(-25)) // second shot
                        .stopAndAdd(shoot.transferOpen())    //transfer open
                        .stopAndAdd(shoot.intakeFar())     //intake far
                        .waitSeconds(.5)      //2 sec delay
                        .stopAndAdd(shoot.transferClose())     //transfer close
                        .stopAndAdd(shoot.intakeOn())
                        .strafeToLinearHeading(new Vector2d(58,70), Math.toRadians(90)) //first row pickup
                        .stopAndAdd(shoot.intakeOff())   //intake off
                        .strafeToLinearHeading(new Vector2d(54,20), Math.toRadians(-25)) // second shot
                        .stopAndAdd(shoot.transferOpen())    //transfer open
                        .stopAndAdd(shoot.intakeFar())     //intake far
                        .waitSeconds(.5)      //2 sec delay
                        .stopAndAdd(shoot.transferClose())     //transfer close
                        .stopAndAdd(shoot.intakeOn())
                        .strafeToLinearHeading(new Vector2d(58,70), Math.toRadians(90)) //first row pickup
                        .stopAndAdd(shoot.intakeOff())   //intake off
                        .strafeToLinearHeading(new Vector2d(54,20), Math.toRadians(-25)) // second shot
                        .stopAndAdd(shoot.transferOpen())    //transfer open
                        .stopAndAdd(shoot.intakeFar())     //intake far
                        .waitSeconds(.5)      //2 sec delay
                        .stopAndAdd(shoot.transferClose())     //transfer close
                        .stopAndAdd(shoot.intakeOn())
                        .strafeToLinearHeading(new Vector2d(58,70), Math.toRadians(90)) //first row pickup
                        .stopAndAdd(shoot.intakeOff())   //intake off
                        .strafeToLinearHeading(new Vector2d(54,20), Math.toRadians(-25)) // second shot
                        .stopAndAdd(shoot.transferOpen())    //transfer open
                        .stopAndAdd(shoot.intakeFar())     //intake far
                        .waitSeconds(.5)      //2 sec delay
                        .stopAndAdd(shoot.transferClose())     //transfer close
                        .strafeToLinearHeading(new Vector2d(62,45), Math.toRadians(-90))
                        .stopAndAdd(shoot.intakeOff())  //intake off
                        .stopAndAdd(shoot.transferClose())  //transfer close


                        .build()
        );
    }
}
