package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@TeleOp(name = "LimelightTurretR", group = "TeleOp")
public class DriveIntakeSlideR extends LinearOpMode {

    // Visión e IMU
    Limelight3A limelight;
    IMU imu;

    // SubSistemas
    private DcMotorEx shooter;
    private DcMotorEx turret;
    private Servo ServoEmpuje1;
    private Servo ServoEmpuje2;
    private ColorSensor Colorsensorn;
    private VoltageSensor batteryVoltageSensor;

    // Parámetros Geométricos para Cálculo de Distancia (en cm)
    private static final double CAMERA_HEIGHT_CM = 35.0;
    private static final double TARGET_HEIGHT_CM = 130.0;
    private static final double CAMERA_PITCH_DEG = 15.0;

    // Ajuste de Distancia a RPM (Medidas calibradas en campo)
    private static final double MIN_DIST_CM = 150.0; // 1.5 metros
    private static final double MAX_DIST_CM = 280.0; // 2.8 metros
    private static final double MIN_RPM = 787.5;    // Promedio entre 775 y 800 RPM a 1.5m
    private static final double MAX_RPM = 950.0;    // RPM a 2.8m

    // Configuración Torreta
    private static final double TURRET_TICKS_PER_REV = 537.7;
    private static final double TICKS_PER_DEGREE = TURRET_TICKS_PER_REV / 360.0;

    private static final double MAX_TURRET_ANGLE_DEG = 90.0;
    private static final double MIN_TURRET_ANGLE_DEG = -90.0;
    private static final double MAX_TURRET_TICKS = MAX_TURRET_ANGLE_DEG * TICKS_PER_DEGREE;
    private static final double MIN_TURRET_TICKS = MIN_TURRET_ANGLE_DEG * TICKS_PER_DEGREE;

    private static final double MAX_TURRET_POWER = 0.40;
    private static final double MIN_TURRET_POWER = 0.08;
    private static final double MANUAL_TURRET_POWER_SCALE = 0.35; // Potencia máxima manual
    private static final double DEADZONE_TX = 0.45;
    private static final double SOFT_ZONE_TX = 2.0;
    private static final double ALIGN_KP = 0.030;

    private double lastTurretPower = 0;
    private static final double TURRET_RAMP = 0.035;

    // Configuración Flywheel
    private final double ENCODER_CPR = 28.0;
    private final double ULTRA_RATIO = 2.89;

    private double kS = 0.08;
    private double kV = 0.000488;
    private double kP = 0.0020;
    private double kI = 0.0001;
    private double kD = 0.00001;

    private double integralSum = 0.0;
    private double lastError = 0.0;
    private ElapsedTime pidTimer = new ElapsedTime();

    private double targetRPM = 0.0;
    private double calculatedRPM = 0.0;
    private final double HIGH_GOAL_RPM = 950.0;
    private final double MID_GOAL_RPM = 787.5;

    // Servos
    private final double POS_REPOSO = 0.0;
    private final double POS_EMPUJE = 1.0;
    private final double POTENCIA_REDUCIDA_FACTOR = 0.5;

    private boolean dpadRightPressed = false;
    private boolean dpadLeftPressed = false;

    @Override
    public void runOpMode() {

        Chassis chassis = new Chassis(hardwareMap, telemetry);
        Robot robot = new Robot(hardwareMap, telemetry);

        // Hardware
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        imu = hardwareMap.get(IMU.class, "imu");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        ServoEmpuje1 = hardwareMap.get(Servo.class, "ServoEmpuje1");
        ServoEmpuje2 = hardwareMap.get(Servo.class, "ServoEmpuje2");
        ServoEmpuje1.setDirection(Servo.Direction.REVERSE);
        ServoEmpuje2.setDirection(Servo.Direction.FORWARD);
        ServoEmpuje1.setPosition(POS_REPOSO);
        ServoEmpuje2.setPosition(POS_REPOSO);

        Colorsensorn = hardwareMap.get(ColorSensor.class, "Colorsensorn");

        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        imu.initialize(new IMU.Parameters(orientation));

        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Robot Inicializado.");
        telemetry.update();

        waitForStart();

        // Centrado inicial de torreta
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(0.25);

        ElapsedTime initTimer = new ElapsedTime();
        initTimer.reset();

        while (opModeIsActive() && turret.isBusy() && initTimer.seconds() < 1.5) {
            telemetry.addLine("Centrando torreta al frente (0°)...");
            telemetry.update();
        }

        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        boolean autoAim = false;
        boolean lastDpadUp = false;
        pidTimer.reset();

        while (opModeIsActive()) {

            double calculatedDistanceCm = -1;

            // =========================================================
            // 1. GAMEPAD 2: TORRETA (AUTO-AIM O MANUAL)
            // =========================================================
            YawPitchRollAngles orientationData = imu.getRobotYawPitchRollAngles();
            double yaw = orientationData.getYaw(AngleUnit.DEGREES);
            limelight.updateRobotOrientation(yaw);

            boolean currentDpadUp = gamepad2.dpad_up;
            if (currentDpadUp && !lastDpadUp) {
                autoAim = !autoAim;
                lastTurretPower = 0;
            }
            lastDpadUp = currentDpadUp;

            double turretPositionTicks = turret.getCurrentPosition();

            // Botón de pánico (Centrar torreta)
            if (gamepad2.dpad_down) {
                autoAim = false;
                if (Math.abs(turretPositionTicks) > 15) {
                    double returnPower = (turretPositionTicks > 0) ? -0.25 : 0.25;
                    turret.setPower(returnPower);
                } else {
                    turret.setPower(0);
                }
            }
            // Modo Automático (Limelight)
            else if (autoAim) {
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid()) {
                    double tx = result.getTx();
                    double ty = result.getTy();

                    calculatedDistanceCm = getDistanceToTargetCm(ty);
                    if (calculatedDistanceCm > 0) {
                        calculatedRPM = calculateRPMFromDistance(calculatedDistanceCm);
                    }

                    double targetTurretPower = 0;

                    if (Math.abs(tx) <= DEADZONE_TX) {
                        targetTurretPower = 0;
                    } else {
                        double absTx = Math.abs(tx);
                        double power = absTx * ALIGN_KP;

                        if (absTx < SOFT_ZONE_TX) {
                            double progress = (absTx - DEADZONE_TX) / (SOFT_ZONE_TX - DEADZONE_TX);
                            progress = Math.max(0, Math.min(1, progress));
                            power *= progress;
                        }

                        power = Math.max(power, MIN_TURRET_POWER);
                        power = Math.min(power, MAX_TURRET_POWER);

                        targetTurretPower = (tx > 0) ? power : -power;
                    }

                    if (turretPositionTicks >= MAX_TURRET_TICKS && targetTurretPower > 0) {
                        targetTurretPower = 0;
                    } else if (turretPositionTicks <= MIN_TURRET_TICKS && targetTurretPower < 0) {
                        targetTurretPower = 0;
                    }

                    lastTurretPower = rampPower(lastTurretPower, targetTurretPower, TURRET_RAMP);
                    turret.setPower(lastTurretPower);

                } else {
                    lastTurretPower = rampPower(lastTurretPower, 0, TURRET_RAMP);
                    turret.setPower(lastTurretPower);
                }
            }
            // Modo Manual (Gamepad 2 Right Stick X)
            else {
                double manualPower = gamepad2.right_stick_x * MANUAL_TURRET_POWER_SCALE;

                // Aplicar límites de software en modo manual
                if (turretPositionTicks >= MAX_TURRET_TICKS && manualPower > 0) {
                    manualPower = 0;
                } else if (turretPositionTicks <= MIN_TURRET_TICKS && manualPower < 0) {
                    manualPower = 0;
                }

                lastTurretPower = rampPower(lastTurretPower, manualPower, TURRET_RAMP);
                turret.setPower(lastTurretPower);
            }

            // =========================================================
            // 2. GAMEPAD 2: ACTIVACIÓN DEL SHOOTER (FLYWHEEL)
            // =========================================================
            if (gamepad2.right_bumper) {
                targetRPM = (calculatedRPM > 0) ? calculatedRPM : HIGH_GOAL_RPM;
            } else {
                if (gamepad2.a) targetRPM = 0.0;
                if (gamepad2.y) targetRPM = HIGH_GOAL_RPM;
                if (gamepad2.x) targetRPM = MID_GOAL_RPM;

                if (gamepad2.dpad_right && !dpadRightPressed) {
                    targetRPM += 50.0;
                    dpadRightPressed = true;
                } else if (!gamepad2.dpad_right) {
                    dpadRightPressed = false;
                }

                if (gamepad2.dpad_left && !dpadLeftPressed) {
                    targetRPM = Math.max(0.0, targetRPM - 50.0);
                    dpadLeftPressed = true;
                } else if (!gamepad2.dpad_left) {
                    dpadLeftPressed = false;
                }
            }

            // =========================================================
            // 3. DETECCIÓN DE COLOR Y PID DEL SHOOTER
            // =========================================================
            int red = Colorsensorn.red();
            int green = Colorsensorn.green();
            int blue = Colorsensorn.blue();

            boolean esAzul = blue > red && blue > green;
            boolean esRojo = red > blue && red > green && green < (red * 0.6);

            double factorPotencia = 1.0;
            if (esAzul || esRojo) {
                factorPotencia = POTENCIA_REDUCIDA_FACTOR;
            }

            double currentRPM = getRPM();
            double error = targetRPM - currentRPM;
            double dt = pidTimer.seconds();
            pidTimer.reset();

            if (targetRPM <= 0) {
                shooter.setPower(0.0);
                integralSum = 0.0;
                lastError = 0.0;
            } else {
                integralSum += error * dt;
                integralSum = Math.min(5.0, Math.max(-5.0, integralSum));

                double derivative = dt > 0 ? (error - lastError) / dt : 0.0;
                lastError = error;

                double feedForward = (kV * targetRPM) + kS;
                double feedbackPID = (kP * error) + (kI * integralSum) + (kD * derivative);

                double rawVoltage = batteryVoltageSensor.getVoltage();
                double voltageMultiplier = 12.0 / Math.max(rawVoltage, 8.0);

                double calculatedPower = (feedForward + feedbackPID) * voltageMultiplier;
                calculatedPower = Math.min(1.0, Math.max(0.0, calculatedPower));

                shooter.setPower(calculatedPower * factorPotencia);
            }

            // =========================================================
            // 4. GAMEPAD 2: SERVOS DE EMPUJE (DISPARO)
            // =========================================================
            if (gamepad2.b) {
                ServoEmpuje1.setPosition(POS_EMPUJE);
                ServoEmpuje2.setPosition(POS_EMPUJE);
            } else {
                ServoEmpuje1.setPosition(POS_REPOSO);
                ServoEmpuje2.setPosition(POS_REPOSO);
            }

            // =========================================================
            // 5. GAMEPAD 1: CHASIS E INTAKE (PILOTO)
            // =========================================================
            chassis.move2(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

            if (gamepad1.right_trigger > 0.2) {
                robot.moveIntake(1);
            } else if (gamepad1.left_trigger > 0.2) {
                robot.moveIntake(-1);
            } else {
                robot.moveIntake(0);
            }

            // =========================================================
            // 6. TELEMETRÍA
            // =========================================================
            telemetry.addData("Modo Torreta", autoAim ? "AUTO (Limelight)" : "MANUAL (Gamepad2 RS_X)");
            telemetry.addData("Ángulo Torreta", "%.1f°", turretPositionTicks / TICKS_PER_DEGREE);
            telemetry.addData("Distancia Limelight", calculatedDistanceCm > 0 ? String.format("%.1f cm (%.2f m)", calculatedDistanceCm, calculatedDistanceCm / 100.0) : "Sin Tag");
            telemetry.addData("RPM Calculada", "%.1f RPM", calculatedRPM);
            telemetry.addData("Shooter Target / Actual", "%.0f / %.0f RPM", targetRPM, currentRPM);
            telemetry.update();
        }

        chassis.stopChassis();
        robot.moveIntake(0);
        shooter.setPower(0.0);
        turret.setPower(0.0);
        limelight.stop();
    }

    private double getDistanceToTargetCm(double ty) {
        double angleToTargetRad = Math.toRadians(CAMERA_PITCH_DEG + ty);
        if (Math.tan(angleToTargetRad) == 0) return -1;
        return (TARGET_HEIGHT_CM - CAMERA_HEIGHT_CM) / Math.tan(angleToTargetRad);
    }

    private double calculateRPMFromDistance(double distanceCm) {
        double clampedDistance = Math.max(MIN_DIST_CM, Math.min(MAX_DIST_CM, distanceCm));
        double progress = (clampedDistance - MIN_DIST_CM) / (MAX_DIST_CM - MIN_DIST_CM);
        return MIN_RPM + (progress * (MAX_RPM - MIN_RPM));
    }

    private double getRPM() {
        double ticksPerSec = shooter.getVelocity();
        return (ticksPerSec / ENCODER_CPR) * 60.0 / ULTRA_RATIO;
    }

    private double rampPower(double current, double target, double maxChange) {
        double difference = target - current;
        if (Math.abs(difference) <= maxChange) {
            return target;
        }
        return (difference > 0) ? current + maxChange : current - maxChange;
    }
}