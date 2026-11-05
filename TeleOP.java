package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * TeleOp para chasis mecanum (4 motores), manejo relativo al robot.
 *
 * Controles (gamepad1):
 *   Stick izquierdo Y  -> avanzar / retroceder
 *   Stick izquierdo X  -> desplazamiento lateral (strafe)
 *   Stick derecho X    -> girar
 *   Bumper derecho     -> modo rapido (mantener presionado; por defecto va lento)
 *
 * Nombres en la configuracion del robot (Configure Robot, en el Driver Station):
 *   front_left, front_right, back_left, back_right
 */
@TeleOp(name = "Mecanum TeleOp", group = "Chassis")
public class TeleOP extends LinearOpMode {

    // Si el robot avanza al reves o algun lado gira mal, cambia estas direcciones.
    private static final DcMotor.Direction DIR_FRONT_LEFT  = DcMotor.Direction.REVERSE;
    private static final DcMotor.Direction DIR_BACK_LEFT   = DcMotor.Direction.REVERSE;
    private static final DcMotor.Direction DIR_FRONT_RIGHT = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction DIR_BACK_RIGHT  = DcMotor.Direction.FORWARD;

    private static final double STRAFE_CORRECTION = 1.1; // el strafe pierde fuerza por la friccion
    private static final double SLOW_SCALE = 0.4;        // velocidad por defecto (modo lento)
    private static final double FAST_SCALE = 1.0;        // velocidad al mantener el bumper derecho
    private static final double DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "front_left");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "front_right");
        DcMotor backLeft   = hardwareMap.get(DcMotor.class, "back_left");
        DcMotor backRight  = hardwareMap.get(DcMotor.class, "back_right");

        frontLeft.setDirection(DIR_FRONT_LEFT);
        backLeft.setDirection(DIR_BACK_LEFT);
        frontRight.setDirection(DIR_FRONT_RIGHT);
        backRight.setDirection(DIR_BACK_RIGHT);

        DcMotor[] motors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addData("Estado", "Listo. Presiona Play");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double forward = deadzone(-gamepad1.left_stick_y);                    // arriba = adelante
            double strafe  = deadzone(gamepad1.left_stick_x) * STRAFE_CORRECTION;
            double turn    = deadzone(gamepad1.right_stick_x);

            // Normaliza para que ninguna potencia pase de 1 y se conserve la direccion.
            double max = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);

            double fl = (forward + strafe + turn) / max;
            double fr = (forward - strafe - turn) / max;
            double bl = (forward - strafe + turn) / max;
            double br = (forward + strafe - turn) / max;

            boolean fastMode = gamepad1.right_bumper;
            double scale = fastMode ? FAST_SCALE : SLOW_SCALE;

            frontLeft.setPower(fl * scale);
            frontRight.setPower(fr * scale);
            backLeft.setPower(bl * scale);
            backRight.setPower(br * scale);

            telemetry.addData("Modo", fastMode ? "Rapido" : "Lento");
            telemetry.addData("Adelante / Lateral / Giro", "%.2f / %.2f / %.2f", forward, strafe, turn);
            telemetry.addData("FL / FR", "%.2f / %.2f", fl * scale, fr * scale);
            telemetry.addData("BL / BR", "%.2f / %.2f", bl * scale, br * scale);
            telemetry.update();
        }
    }

    private double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0.0 : value;
    }
}