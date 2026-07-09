package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@TeleOp(name = "Aim bot", group = "Test")
public final class AimBot extends OpMode {
    Telemetry telemetry;
    Movement movement;
    Limelight3A limelight;

    // PID-регулятор для поворота
    private PIDController pidController;
    private double lastTimestamp = 0;
    private boolean pidActive = false;

    @Override
    public void init() {
        movement = new Movement(
                hardwareMap.get(DcMotor.class, "motor_lf"),
                hardwareMap.get(DcMotor.class, "motor_lr"),
                hardwareMap.get(DcMotor.class, "motor_rf"),
                hardwareMap.get(DcMotor.class, "motor_rr"));
        telemetry = FtcDashboard.getInstance().getTelemetry();
        limelight = hardwareMap.get(Limelight3A.class, "LimeLight3A");
        limelight.pipelineSwitch(0);

        // Инициализация PID (коэффициенты подбираются экспериментально)
        pidController = new PIDController(0.05, 0.01, 0.001);
        pidController.setIntegralLimit(1.0);
    }

    @Override
    public void loop() {
        // 1. Время для dt
        double currentTime = System.nanoTime() / 1e9;
        double dt = (lastTimestamp == 0) ? 0.02 : (currentTime - lastTimestamp);
        lastTimestamp = currentTime;

        // 2. Считывание стиков
        double forward = -gamepad1.left_stick_y;
        double right   =  gamepad1.left_stick_x;
        double rotation = gamepad1.right_stick_x;

        // 3. Мёртвая зона
        final double DEADZONE = 0.05;
        if (Math.abs(forward) < DEADZONE) forward = 0;
        if (Math.abs(right) < DEADZONE) right = 0;
        if (Math.abs(rotation) < DEADZONE) rotation = 0;

        // 4. Режим автонаведения по кнопке X
        if (gamepad1.x) {
            // Активация PID (сброс при первом включении)
            if (!pidActive) {
                pidController.reset();
                pidActive = true;
            }

            // Получение данных от Limelight
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                double tx = result.getTx(); // ошибка: положительная – цель справа
                // Вычисление управляющего сигнала (в диапазоне [-1, 1])
                double pidOutput = pidController.update(tx, dt);
                rotation = pidOutput; // замена сигнала от стика
                telemetry.addData("tx", tx);
                telemetry.addData("PID out", pidOutput);
            } else {
                // Если цель не видна – не вращаемся
                rotation = 0;
                telemetry.addData("tx", "no target");
            }
        } else {
            // При отпускании X сбрасываем флаг (интеграл будет сброшен при следующем нажатии)
            pidActive = false;
            // rotation остаётся от стика
        }

        // 5. Ограничение максимальной скорости (например, 80%)
        double maxSpeed = 0.8;
        forward *= maxSpeed;
        right   *= maxSpeed;
        rotation *= maxSpeed;

        // 6. Передача скоростей в движок Mecanum
        movement.drive(forward, right, rotation);

        // Выводим телеметрию
        telemetry.addData("Forward", forward);
        telemetry.addData("Right", right);
        telemetry.addData("Rotation", rotation);
        telemetry.update();
    }

    @Override
    public void stop() {
        movement.stop();
        limelight.stop();
    }

    @Override
    public void start() {
        limelight.start();
    }
}