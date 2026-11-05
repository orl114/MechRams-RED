package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Robot {

    public DcMotor motorIntake;
    public DcMotor Shoot;

    public Servo servoEmpuje1;
    public Servo servoEmpuje2;

    private static Telemetry telemetry;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {

        Robot.telemetry = telemetry;

        // =========================
        // MOTORES
        // =========================

        motorIntake = hardwareMap.get(
                DcMotor.class,
                "mI"
        );

        Shoot = hardwareMap.get(
                DcMotor.class,
                "shoot"
        );

        // =========================
        // SERVOS
        // =========================

        servoEmpuje1 = hardwareMap.get(
                Servo.class,
                "servoEmpuje1"
        );

        servoEmpuje2 = hardwareMap.get(
                Servo.class,
                "servoEmpuje2"
        );

        // Invertir servo 2
        servoEmpuje2.setDirection(
                Servo.Direction.REVERSE
        );

        // =========================
        // INTAKE
        // =========================

        motorIntake.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        motorIntake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        telemetry.addLine("Robot listo");
        telemetry.update();
    }

    // =========================
    // INTAKE
    // =========================

    public void moveIntake(double power) {
        motorIntake.setPower(power);
    }

    // =========================
    // SERVOS EMPUJE
    // =========================

    public void moveServos() {
        servoEmpuje1.setPosition(1);
        servoEmpuje2.setPosition(1);
    }

    public void stopServos() {
        servoEmpuje1.setPosition(0.5);
        servoEmpuje2.setPosition(0.5);
    }

    // =========================
    // SHOOTER
    // =========================

    public void moveMotorShoot(double power) {
        Shoot.setPower(power);
    }
}
