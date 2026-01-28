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
public class DONOTUSE {

    // ================= Dashboard Tunable PIDF =================
    public static double kP = 22;
    public static double kI = 0;
    public static double kD = 5;
    public static double kF = 13;

    // graphable telemetry values
    public static double leftVelocity = 0;
    public static double rightVelocity = 0;
    public static double targetRPM = 4500;

    public static double errorRPM = 0;

    // GoBILDA 6000 RPM motor
    public static final double TICKS_PER_REV = 28;


    public static double farRPM = 5500;     // long shot
    public static double midRPM = 4000;     // mid shot
    public static double closeRPM = 4300;

    private DcMotorEx flwL;
    private DcMotorEx flwR;
    private DcMotor intake;
    private Servo left;
    private Servo right;
    private Servo brake;

    private final FtcDashboard dashboard = FtcDashboard.getInstance();

    public void init(HardwareMap hwMap) {
        intake = hwMap.get(DcMotor.class, "intake");
        left = hwMap.get(Servo.class, "left");
        right = hwMap.get(Servo.class, "right");
        flwL = hwMap.get(DcMotorEx.class, "flwL");
        flwR = hwMap.get(DcMotorEx.class, "flwR");
        brake = hwMap.get(Servo.class, "brake");

        flwL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flwR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flwR.setDirection(DcMotorSimple.Direction.REVERSE);
        flwL.setDirection(DcMotorSimple.Direction.FORWARD);
        right.setDirection(Servo.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);


        left.scaleRange(0.5, 1.0);
        right.scaleRange(0.5, 1.0);
        transferClose();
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

    // Call this once per loop (in TeleOp)
    public void updateDashboard() {
        TelemetryPacket packet = new TelemetryPacket();

        // read velocities
        leftVelocity = flwL.getVelocity();
        rightVelocity = flwR.getVelocity();

        // convert target to ticks/sec
        double targetTPS = rpmToTicksPerSecond(targetRPM);

        // error in raw rpm
        errorRPM = targetRPM - (leftVelocity / TICKS_PER_REV * 60.0);

        // add graphable data
        packet.put("Left Velocity (tps)", leftVelocity);
        packet.put("Right Velocity (tps)", rightVelocity);
        packet.put("Target (tps)", targetTPS);
        packet.put("Error (rpm)", errorRPM);

        dashboard.sendTelemetryPacket(packet);
    }

    public void shooterOn() {
        setShooterRPM(targetRPM);
    }

    public void shooterOff() {
        flwL.setPower(0);
        flwR.setPower(0);
    }

    // ========== Intake ==========
    public void setIntake(double power) {
        intake.setPower(power);
    }
    public void intakeOn() { setIntake(1.0); }
    public void intakeOff() { setIntake(0.0); }
    public void intakeOut() { setIntake(-1.0); }

    // ========== Transfer Servos ==========
    public void setTransfers(double pos) {
        left.setPosition(pos);
        right.setPosition(pos);
    }
    public void transferOpen() { setTransfers(0.0); }
    public void transferClose() { setTransfers(1.0); }

    // ========== Brake ==========
    public void brakedown() { brake.setPosition(.6); }
    public void brakeup() { brake.setPosition(0.3); }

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
