package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

@TeleOp(name = "LimelightTurretR", group = "TeleOp")
public class DriveIntakeSlideR extends LinearOpMode {

    // Visión e IMU
    Limelight3A limelight;
    IMU imu;

    // SubSistemas
    private DcMotorEx shooter;
    private DcMotorEx turret;
    private VoltageSensor batteryVoltageSensor;

    // Parámetros Geométricos para Cálculo de Distancia (en cm)
    private static final double CAMERA_HEIGHT_CM = 35.0;
    private static final double TARGET_HEIGHT_CM = 130.0;
    private static final double CAMERA_PITCH_DEG = 15.0;

    // Tolerancia de RPM para disparo
    private static final double RPM_TOLERANCE = 25.0;

    // Configuración Torreta
    private static final double MOTOR_TICKS_PER_REV = 537.7;
    private static final double TURRET_GEAR_RATIO = 1.0;
    private static final double TICKS_PER_DEGREE = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    private static final double MAX_TURRET_ANGLE_DEG = 100.0;
    private static final double MIN_TURRET_ANGLE_DEG = -100.0;
    private static final double MAX_TURRET_TICKS = MAX_TURRET_ANGLE_DEG * TICKS_PER_DEGREE;
    private static final double MIN_TURRET_TICKS = MIN_TURRET_ANGLE_DEG * TICKS_PER_DEGREE;

    private static final double MAX_TURRET_POWER = 0.75;
    private static final double MIN_TURRET_POWER = 0.08;
    private static final double MANUAL_TURRET_POWER_SCALE = 0.50;
    private static final double SWEEP_POWER = 0.25;

    private static final double DEADZONE_TX = 0.50;
    private static final double ALIGN_KP = 0.035;
    private static final double GYRO_FF_KP = 0.003;
    private static final double GYRO_FF_SIGN = 1.0;

    // Coeficiente de compensación para Tiro en Movimiento
    private static final double MOVING_LEAD_FACTOR = 0.04;

    // Factor de velocidad del chasis (limitado al 60%)
    private static final double CHASSIS_POWER_SCALE = 0.6;

    // Configuración Flywheel (Masa Metálica + Engranaje 1:1)
    private final double ENCODER_CPR = 28.0;
    private final double ULTRA_RATIO = 2.89;
    private static final double SHOOTER_GEAR_RATIO = 1.0;

    // Ganancias de PID del Shooter optimizadas para respuesta AGRESIVA
    private double kS = 0.08;
    private double kV = 0.000488;
    private double kP = 0.0085;
    private double kI = 0.0020;
    private double kD = 0.00005;

    private double integralSum = 0.0;
    private double maxIntegralPowerContribution = 0.30;
    private double lastError = 0.0;
    private ElapsedTime pidTimer = new ElapsedTime();
    private ElapsedTime telemetryTimer = new ElapsedTime();

    private double targetRPM = 0.0;
    private boolean manualRpmOverride = false; // Permite saber si el piloto usó el D-pad para tomar control manual

    // Filtro anti-parpadeo y Escaneo Automático
    private ElapsedTime tagLostTimer = new ElapsedTime();
    private static final double TAG_MEMORY_TIMEOUT = 0.3;
    private boolean sweepDirectionRight = true;

    private static final double INTAKE_POWER_SCALE = 0.8;

    @Override
    public void runOpMode() {

        Chassis chassis = new Chassis(hardwareMap, telemetry);
        Robot robot = new Robot(hardwareMap, telemetry);

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        imu = hardwareMap.get(IMU.class, "imu");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotor.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        imu.initialize(new IMU.Parameters(orientation));

        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Robot Inicializado (Balística 175 RPM @ 1.5m + PID Agresivo).");
        telemetry.update();

        waitForStart();

        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0.30);

        ElapsedTime initTimer = new ElapsedTime();
        initTimer.reset();

        while (opModeIsActive() && turret.isBusy() && initTimer.seconds() < 1.5) {
            telemetry.addLine("Centrando torreta al frente (0°)...");
            telemetry.update();
        }

        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        boolean autoAim = false;
        boolean lastDpadUp = false;
        boolean lastDpadRight = false;
        boolean lastDpadLeft = false;

        pidTimer.reset();
        tagLostTimer.reset();
        telemetryTimer.reset();

        while (opModeIsActive()) {

            // =========================================================
            // 1. LECTURA DE IMU Y GIROSCORPIO (GYRO FEEDFORWARD)
            // =========================================================
            YawPitchRollAngles orientationData = imu.getRobotYawPitchRollAngles();
            double yaw = orientationData.getYaw(AngleUnit.DEGREES);
            limelight.updateRobotOrientation(yaw);

            AngularVelocity angularVelocity = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
            double chassisYawRate = angularVelocity.zRotationRate;
            double gyroFeedForward = -chassisYawRate * GYRO_FF_KP * GYRO_FF_SIGN;

            boolean currentDpadUp = gamepad2.dpad_up;
            if (currentDpadUp && !lastDpadUp) {
                autoAim = !autoAim;
            }
            lastDpadUp = currentDpadUp;

            double turretPositionTicks = turret.getCurrentPosition();
            double turretAngleDeg = turretPositionTicks / TICKS_PER_DEGREE;
            double desiredTurretPower = 0;

            LLResult result = limelight.getLatestResult();

            if (gamepad2.dpad_down) {
                autoAim = false;
                desiredTurretPower = (turretPositionTicks > 10) ? -0.40 : ((turretPositionTicks < -10) ? 0.40 : 0);
            }
            else if (autoAim) {
                if (result != null && result.isValid() && result.getTa() > 0.0) {
                    tagLostTimer.reset();
                    double tx = result.getTx();

                    // Compensación por Tiro en Movimiento
                    double chassisStrafeVelocity = gamepad1.left_stick_x;
                    double movingLeadCorrection = chassisStrafeVelocity * MOVING_LEAD_FACTOR;
                    double adjustedTx = tx - movingLeadCorrection;

                    if (Math.abs(adjustedTx) > DEADZONE_TX) {
                        desiredTurretPower = (adjustedTx * ALIGN_KP) + gyroFeedForward;
                        desiredTurretPower = Math.max(-MAX_TURRET_POWER, Math.min(MAX_TURRET_POWER, desiredTurretPower));
                        if (Math.abs(desiredTurretPower) < MIN_TURRET_POWER) {
                            desiredTurretPower = (desiredTurretPower > 0) ? MIN_TURRET_POWER : -MIN_TURRET_POWER;
                        }
                    } else {
                        desiredTurretPower = gyroFeedForward;
                    }
                } else {
                    if (tagLostTimer.seconds() < TAG_MEMORY_TIMEOUT) {
                        desiredTurretPower = gyroFeedForward;
                    } else {
                        if (turretAngleDeg >= 45.0) {
                            sweepDirectionRight = false;
                        } else if (turretAngleDeg <= -45.0) {
                            sweepDirectionRight = true;
                        }
                        desiredTurretPower = (sweepDirectionRight ? SWEEP_POWER : -SWEEP_POWER) + gyroFeedForward;
                    }
                }
            }
            else {
                desiredTurretPower = gamepad2.right_stick_x * MANUAL_TURRET_POWER_SCALE;
            }

            desiredTurretPower = applyTurretLimits(turretPositionTicks, desiredTurretPower);
            turret.setPower(desiredTurretPower);

            // =========================================================
            // 2. GAMEPAD 2: CONTROL DE RPM (AUTOMÁTICO POR DISTANCIA + MANUAL OPCIONAL)
            // =========================================================

            // Si la Limelight ve un AprilTag y el piloto no ha forzado un override manual, calculamos RPM automático
            if (!manualRpmOverride && result != null && result.isValid() && result.getTa() > 0.0) {
                double ty = result.getTy(); // Ángulo vertical detectado por la cámara

                // Cálculo de distancia trigonométrica (en cm) usando los parámetros geométricos
                double distanceCm = (TARGET_HEIGHT_CM - CAMERA_HEIGHT_CM) / Math.tan(Math.toRadians(CAMERA_PITCH_DEG + ty));

                // --- TABLA BALÍSTICA CALIBRADA (150 cm = 1.5m -> 175 RPM) ---
                targetRPM = distanceCm * (175.0 / 150.0);
                targetRPM = Math.min(3000.0, Math.max(50.0, targetRPM)); // Rango seguro de RPM
            }

            // Ajuste manual fino de 25 en 25 RPM (toma el control manual si se presiona el D-pad)
            boolean currentDpadRight = gamepad2.dpad_right;
            if (currentDpadRight && !lastDpadRight) {
                targetRPM += 1.0;
                manualRpmOverride = true;
            }
            lastDpadRight = currentDpadRight;

            boolean currentDpadLeft = gamepad2.dpad_left;
            if (currentDpadLeft && !lastDpadLeft) {
                targetRPM += 0.1;
                if (targetRPM < 0) targetRPM = 0.0;
                manualRpmOverride = true;
            }
            lastDpadLeft = currentDpadLeft;

            // Botón X apaga el shooter o resetea el override manual para volver al modo automático balístico
            if (gamepad2.x) {
                targetRPM = 0.0;
                manualRpmOverride = false;
            }

            // =========================================================
            // 3. PID DEL SHOOTER (AGRESIVO Y DE RECUPERACIÓN RÁPIDA)
            // =========================================================
            double currentRPM = getRPM();
            double error = targetRPM - currentRPM;
            double dt = pidTimer.seconds();
            pidTimer.reset();

            if (targetRPM <= 0) {
                shooter.setPower(0.0);
                integralSum = 0.0;
                lastError = 0.0;
            } else {
                if (Math.abs(error) < 250.0) {
                    integralSum += error * dt;
                    double maxIntegralSum = maxIntegralPowerContribution / kI;
                    integralSum = Math.min(maxIntegralSum, Math.max(-maxIntegralSum, integralSum));
                }

                double derivative = dt > 0 ? (error - lastError) / dt : 0.0;
                lastError = error;

                double feedForward = (kV * targetRPM) + kS;
                double feedbackPID = (kP * error) + (kI * integralSum) + (kD * derivative);

                double rawVoltage = batteryVoltageSensor.getVoltage();
                double voltageMultiplier = 12.0 / Math.max(rawVoltage, 8.0);

                double calculatedPower = (feedForward + feedbackPID) * voltageMultiplier;
                calculatedPower = Math.min(1.0, Math.max(0.0, calculatedPower));

                shooter.setPower(calculatedPower);
            }

            // =========================================================
            // 4. GAMEPAD 1: CHASIS (LIMITADO AL 60%) E INTAKE (AL 80%)
            // =========================================================
            chassis.move2(gamepad1.left_stick_y * CHASSIS_POWER_SCALE,
                    gamepad1.left_stick_x * CHASSIS_POWER_SCALE,
                    gamepad1.right_stick_x * CHASSIS_POWER_SCALE);

            if (gamepad1.right_trigger > 0.2) {
                robot.moveIntake(1.0 * INTAKE_POWER_SCALE);
            } else if (gamepad1.left_trigger > 0.2) {
                robot.moveIntake(-1.0 * INTAKE_POWER_SCALE);
            } else {
                robot.moveIntake(0);
            }

            // =========================================================
            // 5. TELEMETRÍA (100 ms)
            // =========================================================
            if (telemetryTimer.milliseconds() > 100) {
                boolean rpmEnRango = Math.abs(targetRPM - currentRPM) <= RPM_TOLERANCE;
                telemetry.addData("Modo RPM", manualRpmOverride ? "MANUAL (D-pad)" : "AUTO (Balístico)");
                telemetry.addData("Modo Torreta", autoAim ? (tagLostTimer.seconds() > TAG_MEMORY_TIMEOUT ? "BUSCANDO (Escaneo)" : "AUTO (Moving)") : "MANUAL");
                telemetry.addData("Ángulo Torreta", "%.1f° (Max ±100°)", turretAngleDeg);
                telemetry.addData("Shooter Target / Actual", "%.0f / %.0f RPM", targetRPM, currentRPM);
                telemetry.addData("Shooter listo", rpmEnRango && targetRPM > 0 ? "SÍ (RPM OK)" : "ESPERANDO...");
                telemetry.update();
                telemetryTimer.reset();
            }
        }

        chassis.stopChassis();
        robot.moveIntake(0);
        shooter.setPower(0.0);
        turret.setPower(0.0);
        limelight.stop();
    }

    private double applyTurretLimits(double currentTicks, double requestedPower) {
        if (currentTicks >= MAX_TURRET_TICKS && requestedPower > 0) {
            return 0.0;
        }
        if (currentTicks <= MIN_TURRET_TICKS && requestedPower < 0) {
            return 0.0;
        }
        return requestedPower;
    }

    private double getRPM() {
        double ticksPerSec = shooter.getVelocity();
        return ((ticksPerSec / ENCODER_CPR) * 60.0 / ULTRA_RATIO) / SHOOTER_GEAR_RATIO;
    }
}