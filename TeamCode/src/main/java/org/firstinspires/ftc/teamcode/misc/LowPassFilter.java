package org.firstinspires.ftc.teamcode.misc;

public class LowPassFilter {
    private double value;
    private boolean initialized = false;

    public double alpha;

    /**
     * @param alpha Коэффициент фильтрации: 0 < alpha <= 1.
     *              Чем меньше alpha, тем сильнее сглаживание.
     */
    public LowPassFilter(double alpha) {
        this.alpha = alpha;
    }
    public LowPassFilter() {
        this.alpha = 1.0;
    }

    public double update(double input) {
        if (!initialized) {
            value = input;
            initialized = true;
        } else {
            value = alpha * input + (1.0 - alpha) * value;
        }

        return value;
    }

    public double get() {
        return value;
    }

    public void reset() {
        initialized = false;
        value = 0;
    }

    public void reset(double value) {
        this.value = value;
        this.initialized = true;
    }
}
