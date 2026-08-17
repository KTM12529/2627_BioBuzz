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
    Regulator pidController;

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
        pidController = new Regulator();
    }

    @Override
    public void loop() {
        pidController.coefficients.pid(RobotConfig.rotP, RobotConfig.rotI, RobotConfig.rotD);
        // Считываем значения стиков с геймпада
        // Левый стик: Y — вперёд/назад, X — вправо/влево
        // Правый стик: X — поворот (по часовой стрелке — положительное значение)
        double forward  = -gamepad1.left_stick_y;  // инвертируем, так как вверх = -1
        double right    =  gamepad1.left_stick_x;
        double rotation =  gamepad1.right_stick_x;

        // Мёртвая зона для устранения дрейфа
        final double DEADZONE = 0.05;
        if (Math.abs(forward) < DEADZONE) forward = 0;
        if (Math.abs(right) < DEADZONE) right = 0;
        if (Math.abs(rotation) < DEADZONE) rotation = 0;

        // Ограничение максимальной скорости (например, 80%)
        double maxSpeed = 0.8;
        forward *= maxSpeed;
        right *= maxSpeed;
        rotation *= maxSpeed;

        if(gamepad1.x) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                double tx = result.getTx();
                rotation = pidController.calculate(-tx, 0);
                // PID на rotation здесь
            }
        }

        // Передаём скорости в движок Mecanum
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
