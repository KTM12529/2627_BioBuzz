package org.firstinspires.ftc.teamcode;

/**
 * Простой PID-регулятор с анти-виндапом (ограничение интегральной составляющей).
 */
public class PIDController {

    private double kp, ki, kd;
    private double integral = 0;
    private double prevError = 0;
    private double integralLimit = 1.0;   // ограничение накопления интеграла
    private boolean firstRun = true;

    /**
     * Конструктор.
     * @param kp пропорциональный коэффициент
     * @param ki интегральный коэффициент
     * @param kd дифференциальный коэффициент
     */
    public PIDController(double kp, double ki, double kd) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        reset();
    }

    /**
     * Обновляет состояние регулятора и возвращает управляющий сигнал.
     * @param error текущая ошибка (целевое - текущее)
     * @param dt время, прошедшее с предыдущего вызова (в секундах)
     * @return выходной сигнал в диапазоне [-1, 1]
     */
    public double update(double error, double dt) {
        if (firstRun) {
            prevError = error;
            integral = 0;
            firstRun = false;
        }

        // Интегральная составляющая с ограничением (анти-виндап)
        integral += error * dt;
        if (integral > integralLimit) integral = integralLimit;
        else if (integral < -integralLimit) integral = -integralLimit;

        // Дифференциальная составляющая
        double derivative = (error - prevError) / dt;

        double output = kp * error + ki * integral + kd * derivative;

        // Ограничение выхода
        output = Math.max(-1.0, Math.min(1.0, output));

        prevError = error;
        return output;
    }

    /**
     * Сбрасывает накопленное состояние (интеграл и предыдущую ошибку).
     */
    public void reset() {
        integral = 0;
        prevError = 0;
        firstRun = true;
    }

    /**
     * Устанавливает лимит для интегральной составляющей (по умолчанию 1.0).
     */
    public void setIntegralLimit(double limit) {
        this.integralLimit = limit;
    }

    /**
     * Изменяет коэффициенты PID на лету.
     */
    public void setPID(double kp, double ki, double kd) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
    }
}