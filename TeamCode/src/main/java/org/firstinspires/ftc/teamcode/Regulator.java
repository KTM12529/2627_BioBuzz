package org.firstinspires.ftc.teamcode;

import java.lang.Math;


/**
 * Classic PID controller with feed-forward and voltage correction.
 * Note that default coefficients values are zeroes excepting kC = 1.
 *
 * @see RegulatorCoefficients
 */
public final class Regulator {
    private double integral;
    private double lastError;
    private double lastTarget;
    private double lastNanoTimeStamp;

    private double _integralLimit;
    private double _lowerOutputLimit, _higherOutputLimit;
    public double lastDerivative, lastFilDerivative;

    public LowPassFilter lpf = new LowPassFilter();

    /**
     * Public coefficients field.
     * If you want to change coefficients, you should use this variable.
     *
     * @see RegulatorCoefficients
     */
    public RegulatorCoefficients coefficients;


    public Regulator(RegulatorCoefficients coefficients) {
        this.coefficients = coefficients;

        integral = 0;
        lastTarget = 0;
        lastNanoTimeStamp = System.nanoTime();

        _lowerOutputLimit = Double.NEGATIVE_INFINITY;
        _higherOutputLimit = Double.POSITIVE_INFINITY;

        _integralLimit = Double.POSITIVE_INFINITY;
    }

    public Regulator() {
        this(new RegulatorCoefficients());
    }


    public Regulator integralLimit(double limit) {
        this._integralLimit = Math.abs(limit);
        return this;
    }

    /**
     * Just wrapper for lowerOutputLimit and higherOutputLimit.
     */
    public Regulator outputRange(double bottom, double top) {
        return this.lowerOutputLimit(bottom).higherOutputLimit(top);
    }

    public Regulator lowerOutputLimit(double limit) {
        _lowerOutputLimit = limit;
        return this;
    }

    public Regulator higherOutputLimit(double limit) {
        _higherOutputLimit = limit;
        return this;
    }


    public double integralLimit() {
        return _integralLimit;
    }

    public double lowerOutputLimit() {
        return _lowerOutputLimit;
    }

    public double higherOutputLimit() {
        return _higherOutputLimit;
    }


    public void resetIntegral() {
        integral = 0;
    }


    private double rawCalculate(double input, double target) {
        final double error = target - input;

        final double currentNanoTimeStamp = System.nanoTime();
        final double dT = (currentNanoTimeStamp - lastNanoTimeStamp) * 1.0e-9;
        lastNanoTimeStamp = currentNanoTimeStamp;

        integral += error * coefficients.i() * dT;
        if (Math.abs(integral) > _integralLimit) {
            integral = _integralLimit * Math.signum(integral);
        }

        lastDerivative = (error - lastError) / dT;
        final double errorDerivative = lpf.update(lastDerivative);
        lastFilDerivative = errorDerivative;
        final double targetDerivative = (target - lastTarget) / dT;

        lastTarget = target;
        lastError = error;

        final double preresult
                = (coefficients.p() * error)
                + integral
                + (coefficients.d() * errorDerivative)
                + (coefficients.v() * target)
                + (coefficients.a() * targetDerivative)
                + (coefficients.s() * Math.signum(target));

        return coefficients.c() * preresult;
    }

    /**
     * Update/calculate...
     */
    public double calculate(double input, double target) {
        final double calculated = rawCalculate(input, target);

         return Math.min(Math.max(calculated, _lowerOutputLimit), _higherOutputLimit);
    }
}
