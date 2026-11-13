package org.firstinspires.ftc.teamcode.modules;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Контроллер фляйвила: два мотора в противоходе, один общий PID по скорости.
 *
 * Два режима:
 *   - {@link #setPower(double)} — ручное управление, PID выключен;
 *   - {@link #setTargetVelocity(double)} + {@link #update()} — замкнутый контур.
 *
 * Все гейны нормированы: цель/текущее в [0..1] от {@link #MAX_VELOCITY}.
 */
@Config
public final class Shooter {
    private final DcMotorEx left, right;

    // --- PID + FF (нормированные величины: v/MAX_VELOCITY) ---
    public static double kP = 10.0;
    public static double kD = 0;   // было 1/kd при kd=12
    public static double kI = 0;  // было 1/kl при kl=150

    public static double MAX_VELOCITY = 2440.0;   // ticks/s при полной мощности
    public static double velocityTol  = 0.0;     // ticks/s
    public static double integralMax  = 0.5;      // анти-windup

    private double  targetVelocity  = 0;
    private double  integral        = 0;
    private double  lastErrorNorm   = 0;
    private boolean integralEnabled = false;

    public Shooter(HardwareMap hw) {
        left  = hw.get(DcMotorEx.class, "poshka");
        right = hw.get(DcMotorEx.class, "poshka2");

        // как в DeviceTest / Robot
        left .setDirection(DcMotorEx.Direction.REVERSE);
        right.setDirection(DcMotorEx.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
    }

    // ==================== API ====================

    /** Целевая скорость в ticks/s. */
    public void setTargetVelocity(double v) { targetVelocity = Math.max(0, v); }

    /** Удобная обёртка: цель как доля от MAX_VELOCITY, [0..1]. */
    public void setTargetPower(double p) {
        setTargetVelocity(clamp(p, 0, 1) * MAX_VELOCITY);
    }

    public void setIntegralEnabled(boolean e) {
        integralEnabled = e;
        if (!e) integral = 0;
    }
    public boolean integralIsEnabled() { return integralEnabled; }

    public double  getTargetVelocity() { return targetVelocity; }
    public double  getVelocity()       { return Math.abs(left.getVelocity()); }
    public boolean atTarget() {
        return Math.abs(getVelocity() - targetVelocity) < velocityTol;
    }

    // ==================== PID ====================

    /** Крутить каждый тик, если работаем в замкнутом контуре. */
    public void update() {
        double current = getVelocity();
        double errNorm = (targetVelocity - current) / MAX_VELOCITY;
        double ff      =  targetVelocity           / MAX_VELOCITY;

        double p = kP * errNorm;
        double d = kD * (errNorm - lastErrorNorm);
        lastErrorNorm = errNorm;

        if (integralEnabled) {
            integral = clamp(integral + errNorm, -integralMax, integralMax);
        } else {
            integral = 0;
        }
        double i = kI * integral;

        applyPower(clamp(ff + p + i + d, -1, 1));
    }

    // ==================== Ручной режим ====================

    /** Прямая мощность, PID не участвует. */
    public void setPower(double p) {
        targetVelocity = 0;
        integral       = 0;
        lastErrorNorm  = 0;
        applyPower(clamp(p, -1, 1));
    }

    /** Погасить моторы, сбросить состояние. */
    public void stop() {
        targetVelocity = 0;
        integral       = 0;
        lastErrorNorm  = 0;
        applyPower(0);
    }

    // ==================== Внутреннее ====================

    /** Противоход: правый мотор идёт с инвертированным знаком. */
    private void applyPower(double p) {
        left .setPower(p);
        right.setPower(-p);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
