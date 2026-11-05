package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "LimelightAA", group = "TeleOp")
public class LimelightAutoAlign extends LinearOpMode {

    private Chassis chassis;
    private Limelight3A limelight;

    // ==============================
    // CONFIGURACIÓN DE ALINEAMIENTO
    // ==============================

    // Potencia máxima
    private static final double MAX_ALIGN_POWER = 0.25;

    // Potencia mínima
    private static final double MIN_ALIGN_POWER = 0.06;

    // Zona en la que consideramos el Tag centrado
    private static final double TX_TOLERANCE = 1.5;

    // Qué tan rápido aumenta la potencia
    private static final double ALIGN_KP = 0.02;


    @Override
    public void runOpMode() {

        // ==============================
        // CHASSIS
        // ==============================

        chassis = new Chassis(hardwareMap, telemetry);
        Robot robot = new Robot(hardwareMap,telemetry);


        // ==============================
        // LIMELIGHT
        // ==============================

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        // Pipeline del AprilTag
        limelight.pipelineSwitch(0);

        limelight.start();


        // ==============================
        // INICIO
        // ==============================

        telemetry.addLine("Robot listo");
        telemetry.addLine("D-pad arriba = Autoalinear");
        telemetry.addLine("Joystick = Manual");
        telemetry.update();

        waitForStart();


        // ==============================
        // LOOP
        // ==============================

        while (opModeIsActive()) {

            //Holaaa esta parte de abajo es para mover el intake
            // Se mueve positivo
            if(gamepad1.right_trigger > 0.2){
                robot.moveIntake(1);
                //Se mueve negativo
            } else if (gamepad1.left_trigger > 0.2) {
                robot.moveIntake(-1);
                //No se mueve
            } else{
                robot.moveIntake(0);
            }


            // =================================
            // MODO AUTOALINEACIÓN
            // =================================

            if (gamepad1.dpad_up) {

                LLResult result =
                        limelight.getLatestResult();


                // ¿Hay un resultado?
                if (result != null && result.isValid()) {

                    double tx = result.getTx();

                    telemetry.addLine("AUTOALINEANDO");
                    telemetry.addData(
                            "TX",
                            "%.2f",
                            tx
                    );


                    // =================================
                    // CALCULAR POTENCIA
                    // =================================

                    double correctionPower =
                            Math.abs(tx) * ALIGN_KP;


                    // Limitar potencia máxima
                    correctionPower =
                            Math.min(
                                    correctionPower,
                                    MAX_ALIGN_POWER
                            );


                    // =================================
                    // CENTRADO
                    // =================================

                    if (Math.abs(tx) <= TX_TOLERANCE) {

                        chassis.stopChassis();

                        telemetry.addLine(
                                "APRILTAG CENTRADO"
                        );
                    }


                    // =================================
                    // TAG A LA DERECHA
                    // =================================

                    else if (tx > TX_TOLERANCE) {

                        correctionPower =
                                Math.max(
                                        correctionPower,
                                        MIN_ALIGN_POWER
                                );

                        chassis.move2(
                                0,
                                -correctionPower,
                                0
                        );

                        telemetry.addLine(
                                "Corrigiendo derecha"
                        );

                        telemetry.addData(
                                "Potencia",
                                "%.2f",
                                correctionPower
                        );
                    }


                    // =================================
                    // TAG A LA IZQUIERDA
                    // =================================

                    else {

                        correctionPower =
                                Math.max(
                                        correctionPower,
                                        MIN_ALIGN_POWER
                                );

                        chassis.move2(
                                0,
                                correctionPower,
                                0
                        );

                        telemetry.addLine(
                                "Corrigiendo izquierda"
                        );

                        telemetry.addData(
                                "Potencia",
                                "%.2f",
                                correctionPower
                        );
                    }


                } else {

                    // =================================
                    // NO HAY APRILTAG
                    // =================================

                    chassis.stopChassis();

                    telemetry.addLine(
                            "Buscando AprilTag..."
                    );
                }


                // =================================
                // MODO MANUAL
                // =================================

            } else {

                chassis.move2(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x
                );

                telemetry.addLine("MODO MANUAL");
            }


            telemetry.update();
        }


        // ==============================
        // FINAL
        // ==============================

        chassis.stopChassis();
        limelight.stop();
    }
}