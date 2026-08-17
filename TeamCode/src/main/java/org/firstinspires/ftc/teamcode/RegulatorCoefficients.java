package org.firstinspires.ftc.teamcode;
// package your.package.path.regulator;


/**
 * User-data coefficients class Regulator.
 * Note that default coefficients values are zeroes excepting kC = 1.
 *
 * @see Regulator
 */
public final class RegulatorCoefficients {
    private double kP;
    private double kI;
    private double kD;
    private double kV;
    private double kA;
    private double kS;
    private double kC;  // voltage correction


    public RegulatorCoefficients() {
        kP = 0;
        kI = 0;
        kD = 0;
        kV = 0;
        kA = 0;
        kS = 0;
        kC = 1;
    }


    public RegulatorCoefficients all(double kP, double kI, double kD, double kV, double kA, double kS, double kC) {
        return this.p(kP).i(kI).d(kD).v(kV).a(kA).s(kS).c(kC);
    }

    public RegulatorCoefficients pid(double kP, double kI, double kD) {
        return this.all(kP, kI, kD, this.kV, this.kA, this.kS, this.kC);
    }

    public RegulatorCoefficients p(double k) {
        this.kP = k;
        return this;
    }

    public RegulatorCoefficients i(double k) {
        this.kI = k;
        return this;
    }

    public RegulatorCoefficients d(double k) {
        this.kD = k;
        return this;
    }

    public RegulatorCoefficients v(double k) {
        this.kV = k;
        return this;
    }

    public RegulatorCoefficients a(double k) {
        this.kA = k;
        return this;
    }

    public RegulatorCoefficients s(double k) {
        this.kS = k;
        return this;
    }

    public RegulatorCoefficients c(double k) {
        this.kC = Math.abs(k);
        return this;
    }


    public double p() {
        return kP;
    }

    public double i() {
        return kI;
    }

    public double d() {
        return kD;
    }

    public double v() {
        return kV;
    }

    public double a() {
        return kA;
    }

    public double s() {
        return kS;
    }

    public double c() {
        return kC;
    }
}
