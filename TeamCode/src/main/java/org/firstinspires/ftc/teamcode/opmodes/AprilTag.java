package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

// Пример распознавания AprilTag
@Disabled
@TeleOp(name = "AprilTag Telemetry", group = "Test")
public class AprilTag extends OpMode {

    private Limelight3A limelight;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "LimeLight3A");
        // limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
    }

    @Override
    public void start() {
        // Запускаем камеру. Без этого getLatestResult() будет возвращать невалидные данные.
        limelight.start();
    }

    @Override
    public void loop() {
        // Получаем последний результат. В новых SDK результат не бывает null,
        // поэтому основная проверка — isValid().
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            // Общие углы наведения (полезно, если в кадре несколько тегов)
            telemetry.addData("LL Tx (deg)", result.getTx());
            telemetry.addData("LL Ty (deg)", result.getTy());

            // Получаем список всех распознанных fiducial-меток (AprilTag)
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            if (fiducials != null && !fiducials.isEmpty()) {
                for (LLResultTypes.FiducialResult tag : fiducials) {
                    telemetry.addData("Tag ID", tag.getFiducialId());
                    telemetry.addData("Tag Tx (deg)", tag.getTargetXDegrees());
                    telemetry.addData("Tag Ty (deg)", tag.getTargetYDegrees());
                    telemetry.addData("Tag Area (%)", tag.getTargetArea());
                    telemetry.addLine("---");
                }
            } else {
                telemetry.addLine("AprilTag не обнаружены");
            }
        } else {
            telemetry.addLine("Limelight: нет валидных данных");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        // Корректно останавливаем камеру при завершении OpMode
        limelight.stop();
    }
}
