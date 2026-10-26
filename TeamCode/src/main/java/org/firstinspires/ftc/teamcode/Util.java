package org.firstinspires.ftc.teamcode;

public final class Util {
    public static double[] rotateVector(double x, double y, double angle) {
        return new double[] {x*Math.cos(angle) - y*Math.sin(angle),
                x*Math.sin(angle) + y*Math.cos(angle)};
    }
}
