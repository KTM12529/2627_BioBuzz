package org.firstinspires.ftc.teamcode.modules;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.misc.RobotConfig;

/**
 * Контроллер фляйвила: два мотора в противоходе, общий P-контур по скорости.
 *
 * Управление только через {@link #start()} / {@link #stop()}.
 * Если скорость отстаёт от целевой сильнее, чем на {@link #velocityTol},
 * регулятор игнорируется и на моторы подаётся полный газ (1.0).
 */
@Config
public final class Shooter {
    private final DcMotorEx left, right;

    // --- P-регулятор (нормированные величины: v/MAX_VELOCITY) ---
    public static double kP = 10.0;

    /** Скорость при полной мощности (ticks/s). */
    public static double MAX_VELOCITY = 2440.0;

    /** Допустимое отставание скорости от целевой (ticks/s).
     *  Если отставание больше — PID игнорируется, на моторы идёт 1.0.
     *  Также используется в {@link #reachedSpeed()}. */
    public static double velocityTol = 50.0;

    private boolean running        = false;
    private double  targetVelocity = 0;

    public Shooter(HardwareMap hw) {
        left  = hw.get(DcMotorEx.class, "poshka");
        right = hw.get(DcMotorEx.class, "poshka2");

        left .setDirection(DcMotorEx.Direction.REVERSE);
        right.setDirection(DcMotorEx.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
    }

    // ==================== API ====================

    /** Запустить пушку на скорости из {@link RobotConfig#shooterPower}. */
    public void start() {
        targetVelocity = RobotConfig.shooterPower * MAX_VELOCITY;
        running = true;
    }

    /** Остановить пушку. */
    public void stop() {
        running = false;
        targetVelocity = 0;
        applyPower(0);
    }

    /** Достигла ли пушка скорости: отставание не больше {@link #velocityTol}.
     *  Если пушка остановлена — false. */
    public boolean reachedSpeed() {
        if (!running) return false;
        return (targetVelocity - getVelocity()) < velocityTol;
    }

    public double  getTargetVelocity() { return targetVelocity; }
    public double  getVelocity()       { return Math.abs(left.getVelocity()); }
    public boolean isRunning()         { return running; }

    // ==================== Контур ====================

    /** Вызывать каждый тик, пока опмод активен. */
    public void update() {
        if (!running) return;

        double current = getVelocity();
        double lag     = targetVelocity - current;

        // Сильно просели — игнорим регулятор, даём полный газ.
        if (lag > velocityTol) {
            applyPower(1.0);
            return;
        }

        double errNorm = lag / MAX_VELOCITY;
        double ff      = targetVelocity / MAX_VELOCITY;
        double p       = kP * errNorm;

        applyPower(clamp(ff + p, -1, 1));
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