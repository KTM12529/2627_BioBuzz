package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Movement;

@TeleOp(name = "TeleOp", group = "Test")
public final class AlyaOp extends OpMode {
    Telemetry telemetry;
    Movement movement;

    @Override
    public void init() {

        movement = new Movement(
                hardwareMap.get(DcMotorEx.class, "motor_lf"),
                hardwareMap.get(DcMotorEx.class, "motor_lr"),
                hardwareMap.get(DcMotorEx.class, "motor_rf"),
                hardwareMap.get(DcMotorEx.class, "motor_rr"));
        telemetry = FtcDashboard.getInstance().getTelemetry();
    }

    @Override
    public void loop() {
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

        // Передаём скорости в движок Mecanum
        movement.driveVel(forward, right, rotation);

        // Выводим телеметрию
        telemetry.addData("Forward", forward);
        telemetry.addData("Right", right);
        telemetry.addData("Rotation", rotation);
        telemetry.update();

//        try {
//            Thread.sleep(10);
//        } catch (InterruptedException e) {
//            throw new RuntimeException(e);
//        }
    }

    @Override
    public void stop() {
        movement.stop();
    }
}
