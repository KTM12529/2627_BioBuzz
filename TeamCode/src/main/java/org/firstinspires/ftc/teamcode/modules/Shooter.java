package org.firstinspires.ftc.teamcode.modules;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.misc.RobotConfig;

/**
 * Контроллер фляйвила: два мотора в противоходе, общий P-контур по скорости.
 *
 * Параметры kP / MAX_VELOCITY / velocityTol — @Config, меняются из FTC Dashboard.
 * Целевая скорость задаётся долей targetPower от MAX_VELOCITY и пересчитывается
 * каждый тик, поэтому изменение MAX_VELOCITY в Dashboard сразу влияет на цель.
 */
@Config
public final class Shooter {
    private final DcMotorEx left, right;
    public final VoltageSensor voltageSensor;

    public double nominalVoltage = 13.00;

        // --- P-регулятор (нормированные величины: v/MAX_VELOCITY) ---
    public static double kP = 11;

    /** Скорость при полной мощности (ticks/s). */
    public static double MAX_VELOCITY = 2040.0;

    /** Допустимое отставание скорости от целевой (ticks/s). */
    public static double velocityTol = 250.0;

    private boolean running        = false;
    private double  targetPower    = 0;

    private boolean speedReached     = false;
    private long    speedReachedAtNs = 0L;

    public Shooter(HardwareMap hw) {
        final double nominalVoltage;
        voltageSensor = hw.get(VoltageSensor.class, "Control Hub");
        left  = hw.get(DcMotorEx.class, "shooter");
        right = hw.get(DcMotorEx.class, "shooter2");

        left .setDirection(DcMotorEx.Direction.FORWARD);
        right.setDirection(DcMotorEx.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
    }

    // ==================== API ====================

    /** Legacy: запуск с мощностью из {@link RobotConfig#shooterPower}. */
    public void start() {
        start(RobotConfig.shooterPower);
    }

    /** Запуск с заданной мощностью (доля от {@link #MAX_VELOCITY}, 0..1). */
    public void start(double power) {
        this.targetPower     = power;
        this.running         = true;
        this.speedReached    = false;
        this.speedReachedAtNs = 0L;
//        if(power == RobotConfig.shooterPowerFast) {
//            MAX_VELOCITY = 2200;
//            RobotConfig.shooterSpeedReachDelaySec = 0.0;
//        } else {
//            MAX_VELOCITY = 2440;
//            RobotConfig.shooterSpeedReachDelaySec = 0.2;
//        }
    }

    /** Динамически поменять целевую мощность, не сбрасывая состояние. */
    public void setTargetPower(double power) {
        this.targetPower = power;
    }

    public void stop() {
        running          = false;
        targetPower      = 0;
        speedReached     = false;
        speedReachedAtNs = 0L;
        applyPower(0);
    }

    /** Достигла ли пушка скорости (lag ≤ velocityTol держится дольше delay). */
    public boolean reachedSpeed() {
        if (!running || !speedReached) return false;
        double heldSec = (System.nanoTime() - speedReachedAtNs) / 1e9;
        return heldSec >= RobotConfig.shooterSpeedReachDelaySec;
    }

    /** Целевая скорость в ticks/s (зависит от текущего MAX_VELOCITY). */
    public double getTargetVelocity() { return targetPower * MAX_VELOCITY; }

    /** Порог скорости, ниже которого пушка считается нераскрученной (target − tol). */
    public double getThresholdVelocity() {
        return Math.max(0, getTargetVelocity() - velocityTol);
    }

    public double  getVelocity()    { return Math.abs(left.getVelocity()); }
    public boolean isRunning()      { return running; }

    // ==================== Контур ====================

    /** Вызывать каждый тик, пока опмод активен. */
    public void update() {
        if (!running) return;

        double targetVelocity = getTargetVelocity();
        double current = getVelocity();
        double lag     = targetVelocity - current;

        // --- Трекинг «скорость достигнута» для reachedSpeed() ---
        if (lag < velocityTol) {
            if (!speedReached) {
                speedReached     = true;
                speedReachedAtNs = System.nanoTime();
            }
        } else {
            speedReached = false;
        }

        // Сильно просели — игнорим регулятор, полный газ.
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

    private void applyPower(double p) {
        double currentVoltage = voltageSensor.getVoltage();
        double compPower = nominalVoltage / currentVoltage;
        double compedVoltage = p * compPower;
        compedVoltage = Math.max(-1.0, Math.min(1.0, compPower));
        left.setPower(p);
        right.setPower(-p);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}