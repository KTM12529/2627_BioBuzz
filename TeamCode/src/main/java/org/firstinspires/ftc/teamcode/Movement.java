package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Класс для управления Mecanum-базой робота.
 * Принимает три скорости: вперёд, вправо и угловую (поворот).
 * Моторы должны быть инициализированы и переданы в конструктор.
 * Имена моторов: motor_lf, motor_lr, motor_rf, motor_rr.
 */
public final class Movement {
    private final DcMotor motorLF;
    private final DcMotor motorLR;
    private final DcMotor motorRF;
    private final DcMotor motorRR;

    /**
     * Конструктор.
     * @param motorLF левый передний мотор
     * @param motorLR левый задний мотор
     * @param motorRF правый передний мотор
     * @param motorRR правый задний мотор
     */
    public Movement(DcMotor motorLF, DcMotor motorLR, DcMotor motorRF, DcMotor motorRR) {
        // При необходимости задаём направления вращения моторов.
        motorLF.setDirection(DcMotorSimple.Direction.FORWARD);
        motorLR.setDirection(DcMotorSimple.Direction.FORWARD);
        motorRF.setDirection(DcMotorSimple.Direction.REVERSE);
        motorRR.setDirection(DcMotorSimple.Direction.REVERSE);

        this.motorLF = motorLF;
        this.motorLR = motorLR;
        this.motorRF = motorRF;
        this.motorRR = motorRR;
        // При необходимости можно задать направления моторов здесь,
        // но обычно это делается в конфигурации робота.
        // Например, если левая сторона инвертирована:
        // motorLF.setDirection(DcMotor.Direction.REVERSE);
        // motorLR.setDirection(DcMotor.Direction.REVERSE);
    }

    /**
     * Устанавливает мощности моторов на основе заданных скоростей.
     * @param forward скорость движения вперёд (положительная — вперёд)
     * @param right   скорость движения вправо (положительная — вправо)
     * @param rotation угловая скорость (положительная — поворот по часовой стрелке, если смотреть сверху)
     */
    public void drive(double forward, double right, double rotation) {
        // Расчёт мощностей по стандартным формулам для Mecanum-базы
        double lf = forward + right - rotation;
        double lr = forward - right - rotation;
        double rf = forward - right + rotation;
        double rr = forward + right + rotation;

        // Нормализация, чтобы ни одна мощность не превышала 1.0
        double max = Math.max(1.0, Math.abs(lf));
        max = Math.max(max, Math.abs(lr));
        max = Math.max(max, Math.abs(rf));
        max = Math.max(max, Math.abs(rr));
        if (max > 1.0) {
            lf /= max;
            lr /= max;
            rf /= max;
            rr /= max;
        }

        motorLF.setPower(lf);
        motorLR.setPower(lr);
        motorRF.setPower(rf);
        motorRR.setPower(rr);
    }

    /**
     * Останавливает все моторы.
     */
    public void stop() {
        motorLF.setPower(0);
        motorLR.setPower(0);
        motorRF.setPower(0);
        motorRR.setPower(0);
    }
}
