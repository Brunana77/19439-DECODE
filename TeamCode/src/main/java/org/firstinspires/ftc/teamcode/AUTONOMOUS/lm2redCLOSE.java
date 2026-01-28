package org.firstinspires.ftc.teamcode.AUTONOMOUS;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointDrive;

@Config
//@Autonomous(name = "LM2 Red Close", group = "Autonomous")
@Disabled
public class lm2redCLOSE extends LinearOpMode {

    public static class ShooterIntake {

        private final DcMotorEx flwL;
        private final DcMotorEx flwR;
        private final DcMotor intake;

        private final Servo leftTrans;
        private final Servo rightTrans;

        // PIDF
        public static double kP = 20;
        public static double kI = 0;
        public static double kD = 5;
        public static double kF = 13;

        public static double TICKS_PER_REV = 28;

        public static double farRPM = 3500;
        public static double midRPM = 4600;
        public static double closeRPM = 3500;

        private double targetRPM = 0;

        public ShooterIntake(HardwareMap hwMap) {
            flwL = hwMap.get(DcMotorEx.class, "flwL");
            flwR = hwMap.get(DcMotorEx.class, "flwR");
            intake = hwMap.get(DcMotor.class, "intake");

            leftTrans = hwMap.get(Servo.class, "left");
            rightTrans = hwMap.get(Servo.class, "right");

            flwL.setDirection(DcMotorSimple.Direction.FORWARD);
            flwR.setDirection(DcMotorSimple.Direction.REVERSE);
            rightTrans.setDirection(Servo.Direction.REVERSE);

            intake.setDirection(DcMotorSimple.Direction.REVERSE);

            // servo ranges
            leftTrans.scaleRange(0.5, 1.0);
            rightTrans.scaleRange(0.5, 1.0);
            rightTrans.setDirection(Servo.Direction.REVERSE);
        }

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
                intake.setPower(1.0);
                return false;
            }
        }

        public Action intakeOn() { return new IntakeOn(); }

        public class IntakeOff implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                intake.setPower(0);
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

        public Action transferOpen() { return new TransferSet(0.0); }

        public Action transferClose() { return new TransferSet(1.0); }

    }

    @Override
    public void runOpMode() {

        Pose2d startPose = new Pose2d(-55, 44, Math.toRadians(135));
        MecanumDrive drive = new PinpointDrive(hardwareMap, startPose);

        ShooterIntake shoot = new ShooterIntake(hardwareMap);

        // ---------------- INIT BLOCK ----------------
        Actions.runBlocking(
                new ParallelAction(
                        shoot.shooterOff(),
                        shoot.intakeOff(),
                        shoot.transferClose()
                )
        );

        waitForStart();
        if (isStopRequested()) return;


        // ================== AUTO ===================
        Actions.runBlocking(

                drive.actionBuilder (new Pose2d(-55,44,Math.toRadians(135)))

                        // spin up shooter
                        .stopAndAdd(shoot.closeShot())
                        .strafeToLinearHeading(new Vector2d(-33,12), Math.toRadians(120))//shootpos FIRST
                        .stopAndAdd(shoot.transferOpen())
                        .stopAndAdd(shoot.intakeOn())
                        .waitSeconds(.5)
                        .stopAndAdd(shoot.shooterOff())
                        .strafeToLinearHeading(new Vector2d(-12,26), Math.toRadians(90))
                        .stopAndAdd(shoot.transferClose())
                        .strafeToLinearHeading(new Vector2d(-12,55), Math.toRadians(90))
                        .stopAndAdd(shoot.intakeOff())
                        .strafeToLinearHeading(new Vector2d(0,45), Math.toRadians(90)) //CLEAR
                        .strafeToLinearHeading(new Vector2d(0,55), Math.toRadians(90)) //CLEAR
                        .stopAndAdd(shoot.closeShot())
                        .strafeToLinearHeading(new Vector2d(-33,12), Math.toRadians(125))//shootpos SECOND
                        .stopAndAdd(shoot.transferOpen())
                        .stopAndAdd(shoot.intakeOn())
                        .waitSeconds(.5)
                        .stopAndAdd(shoot.shooterOff())
                        .strafeToLinearHeading(new Vector2d(12,26), Math.toRadians(90))
                        .stopAndAdd(shoot.transferClose())
                        .strafeToLinearHeading(new Vector2d(12,60), Math.toRadians(90))
                        .stopAndAdd(shoot.intakeOff())
                        .strafeToLinearHeading(new Vector2d(12,50), Math.toRadians(90))
                        .stopAndAdd(shoot.closeShot())
                        .strafeToLinearHeading(new Vector2d(-33,12), Math.toRadians(125))//shootpos THIRD
                        .stopAndAdd(shoot.transferOpen())
                        .stopAndAdd(shoot.intakeOn())
                        .waitSeconds(.5)
                        .stopAndAdd(shoot.shooterOff())
                        .strafeToLinearHeading(new Vector2d(34,26), Math.toRadians(90))
                        .stopAndAdd(shoot.transferClose())
                        .strafeToLinearHeading(new Vector2d(34,60  ), Math.toRadians(90))
                        .waitSeconds(.25)
                        .stopAndAdd(shoot.intakeOff())
                        .stopAndAdd(shoot.closeShot())
                        .strafeToLinearHeading(new Vector2d(-33,12), Math.toRadians(125))//shootpos FOURTH
                        .stopAndAdd(shoot.transferOpen())
                        .stopAndAdd(shoot.intakeOn())
                        .waitSeconds(.5)
                        .strafeToLinearHeading(new Vector2d(-52,16), Math.toRadians(90))
                        .stopAndAdd(shoot.shooterOff())
                        .stopAndAdd(shoot.transferClose())
                        .stopAndAdd(shoot.intakeOff())
                        .waitSeconds(30)
                        .strafeToLinearHeading(new Vector2d(-52.1,16.1), Math.toRadians(90))
                        .build()
        );
    }
}
