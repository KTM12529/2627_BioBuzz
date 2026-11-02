package org.firstinspires.ftc.teamcode.misc;

import com.acmerobotics.dashboard.config.Config;

/**
 * Плавное нарастание/затухание скоростей (fwd, rgt, rot).
 * Время (сек) — сколько занимает полный переход между любыми двумя значениями.
 * Конфигурируется в FTC Dashboard.
 * dt считается внутри по System.nanoTime() между вызовами update().
 */
@Config
public class VelocityRamp {

    public static boolean enabled   = false;
    public static double  transTime = 0.15;
    public static double  rotTime   = 0.15;

    private final double[] vel = new double[3];
    private long prevNs;

    /**
     * Возвращает ссылку на внутренний массив {fwd, rgt, rot} с уже сглаженными значениями.
     * dt вычисляется самостоятельно по времени между вызовами.
     */
    public double[] update(double fwd, double rgt, double rot) {
        long nowNs = System.nanoTime();
        double dt = prevNs == 0 ? 0 : (nowNs - prevNs) / 1e9;
        prevNs = nowNs;

        if (!enabled || dt <= 0) {
            vel[0] = fwd;
            vel[1] = rgt;
            vel[2] = rot;
            return vel;
        }

        double maxT = stepPerTick(transTime, dt);
        double maxR = stepPerTick(rotTime,   dt);

        vel[0] += clamp(fwd - vel[0], maxT);
        vel[1] += clamp(rgt - vel[1], maxT);
        vel[2] += clamp(rot - vel[2], maxR);
        return vel;
    }

    public void reset() {
        vel[0] = vel[1] = vel[2] = 0;
        prevNs = 0;
    }

    public boolean isActive() {
        return enabled
                && Math.abs(vel[0]) + Math.abs(vel[1]) + Math.abs(vel[2]) > 1e-3;
    }

    private static double stepPerTick(double t, double dt) {
        return t <= 1e-6 ? Double.MAX_VALUE : dt / t;
    }

    private static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}