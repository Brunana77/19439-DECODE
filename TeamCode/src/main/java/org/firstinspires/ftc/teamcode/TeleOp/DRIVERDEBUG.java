package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.LM3Shooter;


@Disabled
//@TeleOp(name = "Driver Debug")
public class DRIVERDEBUG extends OpMode {

    /* ================= HARDWARE ================= */
    private final Drivetrain drivetrain = new Drivetrain();
    private final LM3Shooter shooter = new LM3Shooter();

    /* ================= HEADING LOCK TUNING ================= */
    private static final double TARGET_HEADING_DEG = 180;
    private static final double HEADING_KP = 2.0;
    private static final double HEADING_KD = 0.0;

    private static final double MAX_TURN = 1.0;
    private static final double DEADZONE_RAD = Math.toRadians(0.5);
    private static final double MIN_DT = 0.01;
    /* ====================================================== */

    private final ElapsedTime timer = new ElapsedTime();
    private double lastError = 0.0;

    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        shooter.init(hardwareMap);
        timer.reset();
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {

        /* ================= DASHBOARD ================= */
        shooter.updateDashboard();

        /* ================= DRIVE INPUT (GAMEPAD 1) ================= */
        double forward = -gamepad2.left_stick_y;
        double strafe  =  gamepad2.left_stick_x;
        double manualTurn = gamepad2.right_stick_x;

        double speedMult = gamepad2.dpad_left ? 1.0 : 0.8;

        if (gamepad2.options) {
            drivetrain.yawReset();
        }

        /* ================= FIELD CENTRIC ================= */
        double headingRad = drivetrain.yawHeading();

        double rotX = strafe * Math.cos(-headingRad) - forward * Math.sin(-headingRad);
        double rotY = strafe * Math.sin(-headingRad) + forward * Math.cos(-headingRad);

        /* ================= HEADING LOCK ================= */
        boolean headingLock = gamepad2.right_bumper;
        double turn;

        double targetRad = Math.toRadians(TARGET_HEADING_DEG);
        double error = angleWrap(targetRad - headingRad);

        double dt = Math.max(timer.seconds(), MIN_DT);
        timer.reset();

        if (headingLock) {
            if (Math.abs(error) < DEADZONE_RAD) {
                turn = 0.0;
            } else {
                double derivative = (error - lastError) / dt;
                turn = -(HEADING_KP * error + HEADING_KD * derivative);
            }
            lastError = error;
            turn = clamp(turn, -MAX_TURN, MAX_TURN);
        } else {
            turn = manualTurn;
            lastError = error;
        }

        /* ================= DRIVE OUTPUT ================= */
        double denominator = Math.max(
                Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn), 1.0
        );

        drivetrain.fieldCentricDrive(
                rotX * speedMult,
                rotY * speedMult,
                turn * speedMult,
                denominator / speedMult
        );

        /* ================= SHOOTER / INTAKE (GAMEPAD 2) ================= */

        if (gamepad2.left_bumper) {
            shooter.intakeOn();
        } else if (gamepad2.dpad_down) {
            shooter.intakeOn();
            shooter.transferOpen();
        } else {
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

        if (gamepad2.dpad_right) {
            shooter.intakeOut();
        }

        if (gamepad1.a) {
            shooter.brakedown();
        } else {
            shooter.brakeup();
        }

        /* ================= TELEMETRY ================= */
        telemetry.addData("Heading (deg)", Math.toDegrees(headingRad));
        telemetry.addData("Error (deg)", Math.toDegrees(error));
        telemetry.addData("Heading Lock", headingLock);
    }

    @Override
    public void stop() {
        drivetrain.stopMotors();
    }

    /* ================= HELPERS ================= */
    private double angleWrap(double radians) {
        while (radians > Math.PI)  radians -= 2 * Math.PI;
        while (radians < -Math.PI) radians += 2 * Math.PI;
        return radians;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
