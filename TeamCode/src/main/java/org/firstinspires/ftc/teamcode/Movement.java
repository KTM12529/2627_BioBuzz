package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Класс для управления Mecanum-базой робота.
 * Принимает три скорости: вперёд, вправо и угловую (поворот).
 * Моторы должны быть инициализированы и переданы в конструктор.
 * Имена моторов: motor_lf, motor_lr, motor_rf, motor_rr.
 */
@Config
public final class Movement {
    private final DcMotorEx motorLF;
    private final DcMotorEx motorLR;
    private final DcMotorEx motorRF;
    private final DcMotorEx motorRR;
    GoBildaPinpointDriver pinpoint;

    public static double fwdS = 0.2;
    public static double sideS = 0.2;
    public static double fwdV = 0.2;
    public static double sideV = 0.2;
    public static double fwdP = 0.2;
    public static double sideP = 0.2;


    /**
     * Конструктор.
     * @param motorLF левый передний мотор
     * @param motorLR левый задний мотор
     * @param motorRF правый передний мотор
     * @param motorRR правый задний мотор
     */
    public Movement(DcMotorEx motorLF, DcMotorEx motorLR, DcMotorEx motorRF, DcMotorEx motorRR) {
        // При необходимости задаём направления вращения моторов.
        motorLF.setDirection(DcMotorEx.Direction.FORWARD);
        motorLR.setDirection(DcMotorEx.Direction.FORWARD);
        motorRF.setDirection(DcMotorEx.Direction.REVERSE);
        motorRR.setDirection(DcMotorEx.Direction.REVERSE);

        this.motorLF = motorLF;
        this.motorLR = motorLR;
        this.motorRF = motorRF;
        this.motorRR = motorRR;
        // При необходимости можно задать направления моторов здесь,
        // но обычно это делается в конфигурации робота.
        // Например, если левая сторона инвертирована:
        // motorLF.setDirection(DcMotorEx.Direction.REVERSE);
        // motorLR.setDirection(DcMotorEx.Direction.REVERSE);
    }

    public double avgV() {
        return (Math.abs(motorLF.getVelocity()) + Math.abs(motorLR.getVelocity()) + Math.abs(motorRF.getVelocity()) + Math.abs(motorRR.getVelocity())) / 4.0;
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

    public void driveVel(double forward, double right, double rotation) {
        drive(forward, right, rotation);  // TODO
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
