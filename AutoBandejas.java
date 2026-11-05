package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "AutoBandejas", group = "Autonomous")
public class AutoBandejas extends LinearOpMode {

    Chassis chassis;
    Limelight3A limelight;
    VoltageSensor batteryVoltageSensor;

    private static final int APRILTAG_PIPELINE = 0;

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_COMPENSATION_SCALE = 0.7;
    private static final double MAX_COMPENSATION_SCALE = 1.3;

    private static final double MAX_ALIGN_POWER = 0.25;
    private static final double DEADZONE_TX = 0.45;
    private static final double SOFT_ZONE_TX = 2.0;
    private static final double ALIGN_KP = 0.025;
    private static final double TURN_RAMP = 0.025;

    private static final double SEARCH_TURN_POWER = 0.15;

    private static final double TIEMPO_CRUZAR_CANCHA_SEGUNDOS = 2.0;
    private static final double TIEMPO_PEGARSE_PARED_SEGUNDOS = 0.5;
    private static final double TIEMPO_MAX_BUSQUEDA_SEGUNDOS = 3.0;

    private static final int LOST_APRILTAG_CYCLES = 15;

    private int lostAprilTagCounter = 0;
    private boolean enOtroLado = false;


    @Override
    public void runOpMode() {

        chassis = new Chassis(hardwareMap, telemetry);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("AutoBandejas listo");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            checarSiCambioDeLado(result);

            telemetry.addData("Lado actual", enOtroLado ? "CONTRARIO" : "PROPIO");
            telemetry.addData("Voltaje", "%.2f", batteryVoltageSensor.getVoltage());
            telemetry.update();
        }

        chassis.stopChassis();
        limelight.stop();
    }


    private void checarSiCambioDeLado(LLResult result) {

        boolean targetVisible = (result != null && result.isValid());

        if (targetVisible) {

            lostAprilTagCounter = 0;
            return;
        }

        lostAprilTagCounter++;

        if (lostAprilTagCounter >= LOST_APRILTAG_CYCLES) {

            lostAprilTagCounter = 0;
            enOtroLado = !enOtroLado;

            irAlOtroLadoYApuntar();
        }
    }


    private void irAlOtroLadoYApuntar() {

        driveTimed(-0.5, 0, 0, TIEMPO_CRUZAR_CANCHA_SEGUNDOS);
        driveTimed(-0.3, 0, 0, TIEMPO_PEGARSE_PARED_SEGUNDOS);

        double turnPower = 0;
        ElapsedTime searchTimer = new ElapsedTime();

        while (opModeIsActive() && searchTimer.seconds() < TIEMPO_MAX_BUSQUEDA_SEGUNDOS) {

            LLResult result = limelight.getLatestResult();

            boolean targetVisible = (result != null && result.isValid());

            if (!targetVisible) {

                chassis.moveRaw(0, 0, SEARCH_TURN_POWER);
                continue;
            }

            double tx = result.getTx();

            if (Math.abs(tx) <= DEADZONE_TX) {

                chassis.stopChassis();
                break;
            }

            double power = Math.min(Math.abs(tx) * ALIGN_KP, MAX_ALIGN_POWER);
            double target = (tx > 0) ? power : -power;

            turnPower = rampPower(turnPower, target, TURN_RAMP);

            chassis.moveRaw(0, 0, turnPower);
        }

        chassis.stopChassis();
    }


    private double compensateForVoltage(double requestedPower) {

        double currentVoltage = batteryVoltageSensor.getVoltage();

        if (currentVoltage <= 0) {

            return requestedPower;
        }

        double scale = NOMINAL_VOLTAGE / currentVoltage;

        scale = Math.max(MIN_COMPENSATION_SCALE, Math.min(MAX_COMPENSATION_SCALE, scale));

        double compensatedPower = requestedPower * scale;

        return Math.max(-1.0, Math.min(1.0, compensatedPower));
    }


    private void driveTimed(
            double forward,
            double strafe,
            double turn,
            double seconds
    ) {

        ElapsedTime timer = new ElapsedTime();

        double compensatedForward = compensateForVoltage(forward);
        double compensatedStrafe = compensateForVoltage(strafe);
        double compensatedTurn = compensateForVoltage(turn);

        while (opModeIsActive() && timer.seconds() < seconds) {

            chassis.moveRaw(compensatedForward, compensatedStrafe, compensatedTurn);
        }

        chassis.stopChassis();
    }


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