package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.LM3Shooter;

@TeleOp(name = "DRIVER DEBUG")
public class DRIVERDEBUG extends OpMode {

    private final Drivetrain drivetrain = new Drivetrain();
    private final LM3Shooter shooter = new LM3Shooter();

    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        shooter.init(hardwareMap);
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {

        shooter.updateDashboard();

        /* ================= DRIVE INPUT ================= */
        double forward = -gamepad1.left_stick_y;
        double strafe  =  gamepad1.left_stick_x;
        double turn    =  gamepad1.right_stick_x;

        if (gamepad1.options) {
            drivetrain.yawReset();
        }

        /* ================= FIELD CENTRIC ================= */
        double headingRad = drivetrain.yawHeading();

        double rotX = strafe * Math.cos(-headingRad) - forward * Math.sin(-headingRad);
        double rotY = strafe * Math.sin(-headingRad) + forward * Math.cos(-headingRad);

        /* ================= DRIVE OUTPUT ================= */
        double denominator = Math.max(
                Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn),
                1.0
        );

        drivetrain.fieldCentricDrive(
                rotX,
                rotY,
                turn,
                denominator
        );

        /* ================= SHOOTER / INTAKE ================= */

        if (gamepad1.left_bumper) {
            shooter.intakeOn();
        } else if (gamepad1.dpad_down) {
            shooter.intakeOn();
            shooter.transferOpen();
        }
        else if (gamepad1.dpad_up) {
            shooter.intakeFar();
            shooter.transferOpen();
        } else {
            shooter.intakeOff();
            shooter.transferClose();
        }

        if (gamepad1.a) shooter.setCloseShot();
        if (gamepad1.y) shooter.setMidShot();
        if (gamepad1.x) shooter.setFarShot();
        if (gamepad1.b) shooter.shooterOff();
        if (gamepad1.right_bumper) shooter.intakeOut();

        /* ================= TELEMETRY ================= */
        telemetry.addData("Heading (deg)", Math.toDegrees(headingRad));

        telemetry.addData(
                "Flywheel",
                shooter.isFlywheelAtSpeed() ? "READY" : "SPINNING"
        );

        telemetry.addData(
                "Flywheel RPM",
                String.format("%.0f / %.0f",
                        shooter.getFlywheelRPM(),
                        LM3Shooter.targetRPM
                )
        );

        telemetry.addLine(
                shooter.isFlywheelAtSpeed()
                        ? "✅ SHOOTER READY TO FIRE"
                        : "⏳ WAIT FOR FLYWHEEL"
        );
    }

    @Override
    public void stop() {
        drivetrain.stopMotors();
    }
}