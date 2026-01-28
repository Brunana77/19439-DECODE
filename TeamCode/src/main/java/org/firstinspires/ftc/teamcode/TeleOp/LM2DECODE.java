package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.DONOTUSE;


@Disabled
public class LM2DECODE extends OpMode {
    Drivetrain drivetrain = new Drivetrain();
    DONOTUSE shooter = new DONOTUSE();





    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        // intake.init(hardwareMap);
        shooter.init(hardwareMap);
        telemetry.addData("Status", "Initialized");


    }

    @Override
    public void loop() {
        shooter.updateDashboard(); // this makes the graphs work


        // P1 drive code, field centric (up is always up)
        float forward = -gamepad1.left_stick_y;
        float right = gamepad1.left_stick_x;
        float turn = gamepad1.right_stick_x;

        double mult = gamepad1.left_bumper ? 1 : 0.8;

        if (gamepad1.options) {
            drivetrain.yawReset();
        }

        double botHeading = drivetrain.yawHeading();
        double rotX = right * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
        double rotY = right * Math.sin(-botHeading) + forward * Math.cos(-botHeading);
        double denim = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn), 1);

        drivetrain.fieldCentricDrive(rotX * mult, rotY * mult, turn * mult, denim / mult);


        if (gamepad2.left_bumper) {
            shooter.intakeOn();
        }else if (gamepad2.dpad_down){
            shooter.intakeOn();
            shooter.transferOpen();
        }
        else {
            shooter.intakeOff();
            shooter.transferClose();
        }


        if (gamepad2.a) {
            shooter.setCloseShot();
        }

        if (gamepad2.y) {
            shooter.setMidShot();
            shooter.transferOpen();
        }

        if (gamepad2.x) {
            shooter.setFarShot();
        }

        if (gamepad2.b) {
            shooter.shooterOff();
        }



        if (gamepad2.right_bumper) {
            shooter.intakeOut();
        }


        if (gamepad1.a) {
            shooter.brakedown();
        } else {
            shooter.brakeup();

        }

    }



    @Override
    public void stop() {
        drivetrain.stopMotors();
    }
}
