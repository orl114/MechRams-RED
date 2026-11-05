package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "AutoPollen", group = "Autonomous")
public class AutoPollen extends LinearOpMode {

    Chassis chassis;
    DcMotor intake;
    Limelight3A limelight;


    // =========================================================
    // PIPELINE DEL POLLEN
    // =========================================================
    //
    // El Auto-Aim de TeleOp usa el pipeline 0 (AprilTag).
    // El Pollen NO tiene fiducial: configura un pipeline de
    // "Color" o "Neural/Detector" en la interfaz web del
    // Limelight y pon aquí su índice.
    // =========================================================

    private static final int POLLEN_PIPELINE = 1;


    // =========================================================
    // GEOMETRÍA DE LA CÁMARA (¡CALIBRAR!)
    // =========================================================
    //
    // Como la cámara está montada arriba, usamos el ángulo
    // vertical (ty) para estimar la distancia real en pulgadas,
    // en vez de depender del área (ta). Esto es más confiable
    // porque una cámara alta pierde de vista los objetos
    // cercanos ANTES de que se vean grandes en el cuadro.
    //
    // MIDE ESTOS DOS VALORES EN TU ROBOT:
    // -----------------------------------------------------
    private static final double LIMELIGHT_HEIGHT_INCHES = 12.0;

    // Ángulo de la cámara respecto a la horizontal.
    // Positivo = inclinada hacia abajo.
    private static final double LIMELIGHT_MOUNT_ANGLE_DEGREES = 20.0;

    // Altura del centro del pollen sobre el piso
    // (aprox. la mitad de su diámetro, ~2.8-3.6 in).
    private static final double POLLEN_HEIGHT_INCHES = 1.5;


    // =========================================================
    // ALINEACIÓN (mismo esquema que el Auto-Aim de TeleOp)
    // =========================================================

    private static final double MAX_ALIGN_POWER = 0.25;
    private static final double DEADZONE_TX = 0.45;
    private static final double SOFT_ZONE_TX = 2.0;
    private static final double ALIGN_KP = 0.025;


    // =========================================================
    // APROXIMACIÓN (avance controlado por distancia en pulgadas)
    // =========================================================

    // Potencia máxima/mínima de avance
    private static final double MAX_DRIVE_POWER = 0.5;
    private static final double MIN_DRIVE_POWER = 0.15;

    // Ganancia proporcional (potencia por pulgada de distancia)
    private static final double DRIVE_KP_DISTANCE = 0.02;

    // Distancia a partir de la cual dejamos de confiar en la
    // cámara y hacemos un empujón final "a ciegas". CALIBRAR:
    // debe ser un poco MAYOR a la distancia real donde el
    // Limelight deja de ver el pollen.
    private static final double BLIND_APPROACH_DISTANCE_INCHES = 8.0;


    // =========================================================
    // EMPUJÓN FINAL CIEGO
    // =========================================================

    // Potencia fija durante el tramo ciego
    private static final double BLIND_DRIVE_POWER = 0.5;

    // Cuánto tiempo avanzar a ciegas. CALIBRAR según qué tan
    // rápido se mueve tu robot a BLIND_DRIVE_POWER y cuánta
    // distancia real queda por recorrer.
    private static final double BLIND_APPROACH_TIME_SECONDS = 0.5;

    private final ElapsedTime blindTimer = new ElapsedTime();


    // =========================================================
    // BÚSQUEDA (cuando no hay pollen a la vista)
    // =========================================================

    private static final double SEARCH_TURN_POWER = 0.15;

    // Ciclos sin ver el pollen antes de considerarlo "perdido"
    // (solo aplica en BUSCANDO/ALINEANDO, antes de comprometerse
    // al acercamiento; en AVANZANDO, perderlo ya no vuelve a
    // BUSCANDO, ver handleAvanzando).
    private static final int LOST_TARGET_CYCLES = 10;


    // =========================================================
    // SUAVIZADO DE POTENCIA
    // =========================================================

    private static final double TURN_RAMP = 0.025;
    private static final double DRIVE_RAMP = 0.04;

    private double lastTurnPower = 0;
    private double lastDrivePower = 0;


    // =========================================================
    // TIEMPO DE RECOLECCIÓN FINAL
    // =========================================================

    private static final double COLLECT_TIME_SECONDS = 0.6;

    private final ElapsedTime collectTimer = new ElapsedTime();


    // =========================================================
    // ESTADOS DEL AUTÓNOMO
    // =========================================================

    private enum State {
        BUSCANDO,
        ALINEANDO,
        AVANZANDO,
        CIEGO_AVANZANDO,
        RECOLECTANDO,
        TERMINADO
    }

    private State state = State.BUSCANDO;

    private int lostCounter = 0;


    @Override
    public void runOpMode() {

        // =====================================================
        // HARDWARE
        // =====================================================

        chassis = new Chassis(hardwareMap, telemetry);

        intake = hardwareMap.get(DcMotor.class, "inligas");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(POLLEN_PIPELINE);
        limelight.start();

        telemetry.addLine("Autónomo listo: buscar y recolectar POLLEN");
        telemetry.update();

        waitForStart();


        // =====================================================
        // LOOP PRINCIPAL
        // =====================================================

        while (opModeIsActive() && state != State.TERMINADO) {

            LLResult result = limelight.getLatestResult();

            boolean targetVisible =
                    (result != null && result.isValid());

            switch (state) {

                case BUSCANDO:
                    handleBuscando(targetVisible);
                    break;

                case ALINEANDO:
                    handleAlineando(targetVisible, result);
                    break;

                case AVANZANDO:
                    handleAvanzando(targetVisible, result);
                    break;

                case CIEGO_AVANZANDO:
                    handleCiegoAvanzando();
                    break;

                case RECOLECTANDO:
                    handleRecolectando();
                    break;

                case TERMINADO:
                    break;
            }

            telemetry.addData("Estado", state);
            telemetry.update();
        }


        // =====================================================
        // APAGAR TODO
        // =====================================================

        chassis.stopChassis();
        intake.setPower(0);
        limelight.stop();
    }


    // =========================================================
    // ESTADO: BUSCANDO
    // =========================================================

    private void handleBuscando(boolean targetVisible) {

        if (targetVisible) {

            telemetry.addLine("POLLEN ENCONTRADO");

            lastTurnPower = 0;
            lostCounter = 0;

            state = State.ALINEANDO;

            return;
        }

        chassis.moveRaw(0, 0, SEARCH_TURN_POWER);
    }


    // =========================================================
    // ESTADO: ALINEANDO
    // =========================================================

    private void handleAlineando(
            boolean targetVisible,
            LLResult result
    ) {

        if (!targetVisible) {

            lostCounter++;

            if (lostCounter >= LOST_TARGET_CYCLES) {

                lostCounter = 0;
                lastTurnPower = 0;

                state = State.BUSCANDO;
            }

            return;
        }

        lostCounter = 0;

        double tx = result.getTx();

        double targetTurnPower;

        if (Math.abs(tx) <= DEADZONE_TX) {

            targetTurnPower = 0;

        } else {

            double absTx = Math.abs(tx);
            double power = absTx * ALIGN_KP;

            if (absTx < SOFT_ZONE_TX) {

                double progress =
                        (absTx - DEADZONE_TX)
                                / (SOFT_ZONE_TX - DEADZONE_TX);

                progress = Math.max(0, Math.min(1, progress));

                power *= progress;
            }

            power = Math.min(power, MAX_ALIGN_POWER);

            targetTurnPower = (tx > 0) ? power : -power;
        }

        lastTurnPower = rampPower(lastTurnPower, targetTurnPower, TURN_RAMP);

        chassis.moveRaw(0, 0, lastTurnPower);

        telemetry.addData("TX", "%.2f", tx);
        telemetry.addData("Turn", "%.3f", lastTurnPower);

        if (targetTurnPower == 0) {

            lastDrivePower = 0;
            intake.setPower(1);

            state = State.AVANZANDO;
        }
    }


    // =========================================================
    // ESTADO: AVANZANDO
    // =========================================================
    // Avanza usando distancia real (calculada con ty), no área.
    // Si la cámara pierde el pollen aquí, YA NO volvemos a
    // BUSCANDO: asumimos que se acercó demasiado para que la
    // cámara (montada arriba) lo siga viendo, y pasamos al
    // empujón final ciego.
    // =========================================================

    private void handleAvanzando(
            boolean targetVisible,
            LLResult result
    ) {

        if (!targetVisible) {

            telemetry.addLine("Pollen fuera de vista: asumiendo cercanía, empujón ciego");

            blindTimer.reset();

            state = State.CIEGO_AVANZANDO;

            return;
        }

        lostCounter = 0;

        double tx = result.getTx();
        double ty = result.getTy();

        double distanceInches = estimateDistanceInches(ty);

        // -----------------------------------------------
        // CORRECCIÓN DE ÁNGULO MIENTRAS AVANZA
        // -----------------------------------------------

        double targetTurnPower = 0;

        if (Math.abs(tx) > DEADZONE_TX) {

            double power = Math.min(Math.abs(tx) * ALIGN_KP, MAX_ALIGN_POWER);

            targetTurnPower = (tx > 0) ? power : -power;
        }

        lastTurnPower = rampPower(lastTurnPower, targetTurnPower, TURN_RAMP);

        // -----------------------------------------------
        // ¿YA ESTAMOS LO BASTANTE CERCA?
        // -----------------------------------------------

        if (distanceInches <= BLIND_APPROACH_DISTANCE_INCHES) {

            lastDrivePower = 0;

            blindTimer.reset();

            state = State.CIEGO_AVANZANDO;

            return;
        }

        // -----------------------------------------------
        // AVANCE PROPORCIONAL A LA DISTANCIA RESTANTE
        // -----------------------------------------------

        double power = distanceInches * DRIVE_KP_DISTANCE;

        power = Math.max(power, MIN_DRIVE_POWER);
        power = Math.min(power, MAX_DRIVE_POWER);

        lastDrivePower = rampPower(lastDrivePower, power, DRIVE_RAMP);

        // Convención igual al Auto-Aim de TeleOp: negativo = avanzar.
        // Si el robot retrocede en vez de acercarse, quita el "-".

        chassis.moveRaw(-lastDrivePower, 0, lastTurnPower);

        telemetry.addData("TX", "%.2f", tx);
        telemetry.addData("TY", "%.2f", ty);
        telemetry.addData("Distancia (in)", "%.1f", distanceInches);
        telemetry.addData("Drive", "%.3f", lastDrivePower);
    }


    // =========================================================
    // ESTADO: CIEGO_AVANZANDO
    // =========================================================
    // Ya no vemos el pollen (o está dentro de la zona ciega de
    // la cámara). Seguimos derecho un tramo corto y con tiempo
    // fijo, dejando que la corrección de giro decaiga a 0.
    // =========================================================

    private void handleCiegoAvanzando() {

        lastTurnPower = rampPower(lastTurnPower, 0, TURN_RAMP);

        chassis.moveRaw(-BLIND_DRIVE_POWER, 0, lastTurnPower);

        telemetry.addData("Tiempo ciego", "%.2f", blindTimer.seconds());

        if (blindTimer.seconds() >= BLIND_APPROACH_TIME_SECONDS) {

            lastDrivePower = 0;
            lastTurnPower = 0;

            collectTimer.reset();

            state = State.RECOLECTANDO;
        }
    }


    // =========================================================
    // ESTADO: RECOLECTANDO
    // =========================================================

    private void handleRecolectando() {

        chassis.stopChassis();

        intake.setPower(1);

        if (collectTimer.seconds() >= COLLECT_TIME_SECONDS) {

            intake.setPower(0);

            state = State.TERMINADO;
        }
    }


    // =========================================================
    // ESTIMAR DISTANCIA CON EL ÁNGULO VERTICAL (ty)
    // =========================================================
    //
    // Fórmula estándar de Limelight para objetivos en el piso.
    // VALÍDALA en tu robot: imprime "Distancia (in)" en
    // telemetry, acerca el robot a mano y confirma que el
    // número BAJA. Si sube, da negativo, o se comporta raro,
    // ajusta el signo de LIMELIGHT_MOUNT_ANGLE_DEGREES.
    // =========================================================

    private double estimateDistanceInches(double ty) {

        double angleDegrees = LIMELIGHT_MOUNT_ANGLE_DEGREES + ty;
        double angleRadians = Math.toRadians(angleDegrees);

        return (LIMELIGHT_HEIGHT_INCHES - POLLEN_HEIGHT_INCHES)
                / Math.tan(angleRadians);
    }


    // =========================================================
    // RAMPA DE POTENCIA (idéntica a la del TeleOp)
    // =========================================================

    private double rampPower(
            double current,
            double target,
            double maxChange
    ) {

        double difference = target - current;

        if (Math.abs(difference) <= maxChange) {

            return target;
        }

        if (difference > 0) {

            return current + maxChange;

        } else {

            return current - maxChange;
        }
    }
}