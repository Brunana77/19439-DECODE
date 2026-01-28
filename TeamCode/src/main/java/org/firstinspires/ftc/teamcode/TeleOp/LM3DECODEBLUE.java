package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.roadrunner.ftc.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PinpointDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.LM3Shooter;

@TeleOp(name = "LM3 DECODE BLUE")
public class LM3DECODEBLUE extends OpMode {

    /* ================= HARDWARE ================= */
    private final Drivetrain drivetrain = new Drivetrain();



    private final LM3Shooter shooter = new LM3Shooter();

    /* ================= HEADING LOCK TUNING ================= */
    private static final double FAR_HEADING_DEG = 115;
    private static final double CLOSE_HEADING_DEG = 150;
    private static final double HEADING_KP = 1.5;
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
        double flywheelRPM = shooter.getFlywheelRPM();

        /* ================= DASHBOARD ================= */
        shooter.updateDashboard();

        /* ================= DRIVE INPUT (GAMEPAD 1) ================= */
        double forward = -gamepad1.left_stick_y;
        double strafe  =  gamepad1.left_stick_x;
        double manualTurn = gamepad1.right_stick_x;


        if (gamepad1.options) {
            drivetrain.yawReset();
        }

        /* ================= FIELD CENTRIC ================= */
        double headingRad = drivetrain.yawHeading();

        double rotX = strafe * Math.cos(-headingRad) - forward * Math.sin(-headingRad);
        double rotY = strafe * Math.sin(-headingRad) + forward * Math.cos(-headingRad);

        /* ================= HEADING LOCK ================= */
        boolean driveHeadingLock = gamepad1.right_bumper;
        boolean shootHeadingLock = gamepad1.left_bumper;

        boolean headingLock = driveHeadingLock || shootHeadingLock;

        double turn;
        double targetDeg = driveHeadingLock
                ? FAR_HEADING_DEG
                : CLOSE_HEADING_DEG;

        double targetRad = Math.toRadians(targetDeg);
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
        double appliedTurn = turn;
        double appliedRotX = rotX;
        double appliedRotY = rotY;

        double appliedDenominator = Math.max(
                Math.abs(appliedRotY) + Math.abs(appliedRotX) + Math.abs(appliedTurn),
                1.0
        );

        drivetrain.fieldCentricDrive(
                appliedRotX,
                appliedRotY,
                appliedTurn,
                appliedDenominator
        );


        /* ================= SHOOTER / INTAKE (GAMEPAD 2) ================= */




        if (gamepad2.left_bumper) {
            shooter.intakeOn();
        } else if (gamepad2.dpad_down) {
            shooter.intakeOn();
            shooter.transferOpen();
         }
        else if (gamepad2.dpad_up) {
            shooter.intakeFar();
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

        if (gamepad1.dpad_down) {
            shooter.brakedown();
        }



        /* ================= TELEMETRY ================= */
        telemetry.addData("Heading (deg)", Math.toDegrees(headingRad));
        telemetry.addData("Error (deg)", Math.toDegrees(error));
        telemetry.addData("Heading Lock", headingLock);
        telemetry.addData("Heading Mode",
                shootHeadingLock ? "SHOOT"
                        : driveHeadingLock ? "DRIVE"
                        : "MANUAL");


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
