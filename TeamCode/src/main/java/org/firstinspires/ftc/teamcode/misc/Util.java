package org.firstinspires.ftc.teamcode.misc;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.expo;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.fieldCentric;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.stickDeadzone;

public final class Util {
    public static double[] rotateVector(double x, double y, double angle) {
        return new double[] {x*Math.cos(angle) - y*Math.sin(angle),
                x*Math.sin(angle) + y*Math.cos(angle)};
    }

    /**
     * Возвращает вектор (x, y), повёрнутый на angle, если включён field-centric,
     * иначе — без изменений (robot-centric).
     */
    public static double[] applyControlFrame(double x, double y, double angle) {
        return fieldCentric ? rotateVector(x, y, angle) : new double[] {x, y};
    }

    public static double normalizeAngle(double a) {
        while (a >  Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public static double stick(double v) {
        double a = Math.abs(v);
        return a < stickDeadzone ? 0
                : Math.copySign(Math.pow((a - stickDeadzone) / (1 - stickDeadzone), expo), v);
    }
}