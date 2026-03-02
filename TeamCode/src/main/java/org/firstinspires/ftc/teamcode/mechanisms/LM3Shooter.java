package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class LM3Shooter {

    // ================= Dashboard Tunable PIDF =================
    public static double kP = 40;
    public static double kI = 0.01;
    public static double kD = 4;
    public static double kF = 14.5;

    // ================= Flywheel Ready Detection =================
    public static double READY_TOLERANCE_RPM = 100;

    // graphable telemetry values
    public static double leftVelocity = 0;
    public static double rightVelocity = 0;
    public static double targetRPM = 4500;
    public static double errorRPM = 0;

    // GoBILDA 6000 RPM motor
    public static final double TICKS_PER_REV = 28;

    public static double farRPM = 4250;
    public static double midRPM = 0;
    public static double closeRPM = 3700;

    private DcMotorEx flwL;
    private DcMotorEx flwR;
    private DcMotor intakeL;
    private Servo left;
    private Servo right;
    private Servo brake;

    private DcMotor intakeR;





    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    public void init(HardwareMap hwMap) {
        intakeL = hwMap.get(DcMotor.class, "intake");
        intakeR = hwMap.get(DcMotor.class, "intakeR");
        left = hwMap.get(Servo.class, "left");
        right = hwMap.get(Servo.class, "right");
        flwL = hwMap.get(DcMotorEx.class, "flwL");
        flwR = hwMap.get(DcMotorEx.class, "flwR");
        brake = hwMap.get(Servo.class, "brake");

        flwL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flwR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flwR.setDirection(DcMotorSimple.Direction.REVERSE);
        flwL.setDirection(DcMotorSimple.Direction.FORWARD);
        right.setDirection(Servo.Direction.REVERSE);
        intakeL.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeR.setDirection(DcMotorSimple.Direction.REVERSE );
        brake.setDirection( Servo.Direction.FORWARD);

        left.scaleRange(0.5, 1.0);
        right.scaleRange(0.5, 1.0);
        transferClose();
        brakeup();
    }

    private double rpmToTicksPerSecond(double rpm) {
        return (rpm / 60.0) * TICKS_PER_REV;
    }

    // ========== PIDF Velocity Shooter Control ==========
    public void setShooterRPM(double rpm) {
        double tps = rpmToTicksPerSecond(rpm);

        flwL.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        flwR.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        flwL.setVelocity(tps);
        flwR.setVelocity(tps);
    }

    // Call once per loop
    public void updateDashboard() {
        TelemetryPacket packet = new TelemetryPacket();

        leftVelocity = flwL.getVelocity();
        rightVelocity = flwR.getVelocity();

        double targetTPS = rpmToTicksPerSecond(targetRPM);

        errorRPM = targetRPM - getFlywheelRPM();

        packet.put("Left Velocity (tps)", leftVelocity);
        packet.put("Right Velocity (tps)", rightVelocity);
        packet.put("Target (tps)", targetTPS);
        packet.put("Error (rpm)", errorRPM);
        packet.put("Flywheel Ready", isFlywheelAtSpeed());

        dashboard.sendTelemetryPacket(packet);
    }

    // ================= Flywheel Helpers =================

    public double getFlywheelRPM() {
        double leftRPM = (flwL.getVelocity() / TICKS_PER_REV) * 60.0;
        double rightRPM = (flwR.getVelocity() / TICKS_PER_REV) * 60.0;
        return (leftRPM + rightRPM) / 2.0;
    }

    public boolean isFlywheelAtSpeed() {
        return Math.abs(targetRPM - getFlywheelRPM()) <= READY_TOLERANCE_RPM;
    }

    // ========== Shooter Controls ==========
    public void shooterOn() {
        setShooterRPM(targetRPM);
    }

    public void shooterOff() {
        flwL.setPower(0);
        flwR.setPower(0);
    }

    // ========== Intake ==========
    public void setIntakeL(double power) {
        intakeL.setPower(power);
        intakeR.setPower(power);
    }
    public void intakeOn() { setIntakeL(1.0); }
    public void intakeOff() { setIntakeL(0.0); }
    public void intakeOut() { setIntakeL(-1.0); }

    public void intakeFar () { setIntakeL(0.5);}

    public void intakeClose () { setIntakeL(0.75);}

    // ========== Transfer Servos ==========
    public void setTransfers(double pos) {
        left.setPosition(pos);
        right.setPosition(pos);
    }
    public void transferOpen() { setTransfers(.5); }
    public void transferClose() { setTransfers(0); }

    // ========== Brake ==========
    public void brakedown() { brake.setPosition(0.8); }

    public void brakeup() { brake.setPosition(0.6); }

    // ========== Presets ==========
    public void setFarShot() {
        targetRPM = farRPM;
        setShooterRPM(targetRPM);
    }

    public void setMidShot() {
        targetRPM = midRPM;
        setShooterRPM(targetRPM);
    }

    public void setCloseShot() {
        targetRPM = closeRPM;
        setShooterRPM(targetRPM);
    }
}
