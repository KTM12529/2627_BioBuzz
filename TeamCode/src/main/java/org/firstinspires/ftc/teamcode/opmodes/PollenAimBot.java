package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Movement;
import org.firstinspires.ftc.teamcode.Regulator;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.List;


@TeleOp(name = "Pollen aim bot", group = "Test")
public final class PollenAimBot extends OpMode {
    Telemetry telemetry;
    Movement movement;
    Limelight3A limelight;
    Regulator forwardRegulator;
    Regulator rotRegulator;


    @Override
    public void init() {
        movement = new Movement(
                hardwareMap.get(DcMotorEx.class, "motor_lf"),
                hardwareMap.get(DcMotorEx.class, "motor_lr"),
                hardwareMap.get(DcMotorEx.class, "motor_rf"),
                hardwareMap.get(DcMotorEx.class, "motor_rr"));
        telemetry = FtcDashboard.getInstance().getTelemetry();
        limelight = hardwareMap.get(Limelight3A.class, "LimeLight3A");
        limelight.pipelineSwitch(1);
        forwardRegulator = new Regulator();
        rotRegulator = new Regulator();
    }

    @Override
    public void loop() {
        forwardRegulator.coefficients.pid(RobotConfig.forwardP, RobotConfig.forwardI, RobotConfig.forwardD);
        rotRegulator.coefficients.pid(RobotConfig.pollenRotP, RobotConfig.pollenRotI, RobotConfig.pollenRotD);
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
                rotation = rotRegulator.calculate(-tx, 0);
                // PID на rotation здесь

                List<LLResultTypes.ColorResult> colorResults = result.getColorResults();

                for (LLResultTypes.ColorResult cr : colorResults) {
                    double txDegrees = cr.getTargetXDegrees();
                    double ta = cr.getTargetArea();
                    double distance = 1 / Math.sqrt(ta);

                    rotation = rotRegulator.calculate(-txDegrees, 0);
                    // forward = forwardRegulator.calculate(-distance, 0);

                    telemetry.addData("DIST", distance);
                    telemetry.addData("X_DEG", txDegrees);
                }
            }
        }

    // Передаём скорости в движок Mecanum
        movement.driveVel(forward, right, rotation);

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
