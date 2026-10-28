package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Util.rotateVector;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Config
public final class Movement {
    private final DcMotorEx mLF, mLR, mRF, mRR;
    private GoBildaPinpointDriver pinpoint;

    // --- внутренний P/V/S по скорости (rotation: >0 = CW, как было) ---
    public static double fwdP  = 0.5, fwdV  = 1, fwdS  = 0.04;
    public static double sideP = 0.5, sideV = 1, sideS = 0.06;
    public static double rotP  = 0.05, rotV = 1, rotS = 0.043;

    // масштабы: вход driveVel [-1..1] → м/с, м/с, рад/с
    public static double MAX_FWD_VEL  = 1.4;
    public static double MAX_SIDE_VEL = 1.4;
    public static double MAX_ROT_VEL  = 6.0;

    // --- внешний P по позиции (каскад над driveVel) ---
    public static double posP   = 3.0;                 // м/с на метр ошибки
    public static double yawP   = 4.0;                 // рад/с на радиан ошибки
    public static double posTol = 0.02;                // м
    public static double yawTol = Math.toRadians(2.0);

    public Movement(DcMotorEx lf, DcMotorEx lr, DcMotorEx rf, DcMotorEx rr) {
        this.mLF = lf; this.mLR = lr; this.mRF = rf; this.mRR = rr;
        lf.setDirection(DcMotorEx.Direction.FORWARD);
        lr.setDirection(DcMotorEx.Direction.FORWARD);
        rf.setDirection(DcMotorEx.Direction.REVERSE);
        rr.setDirection(DcMotorEx.Direction.REVERSE);
        for (DcMotorEx m : new DcMotorEx[]{lf, lr, rf, rr}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        }
    }

    public void setPinpoint(GoBildaPinpointDriver p) { this.pinpoint = p; }
    public Pose2D getPose() { requirePinpoint(); return pinpoint.getPosition(); }

    // =====================================================================
    // Ручное управление: forward/right/rotation в [-1..1].
    // rotation > 0 → робот по часовой.
    // =====================================================================
    public void driveVel(double forward, double right, double rotation) {
        requirePinpoint();
        double[] loc = rotateVector(
                pinpoint.getVelX(DistanceUnit.METER),
                pinpoint.getVelY(DistanceUnit.METER),
                -pinpoint.getHeading(AngleUnit.RADIANS));
        double curFwd  =  loc[0];
        double curSide = -loc[1];
        double curRot  = -pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        double corrF = fwdP  * (forward  * MAX_FWD_VEL  - curFwd)  + fwdV  * forward  + ff(forward,  fwdS);
        double corrS = sideP * (right    * MAX_SIDE_VEL - curSide) + sideV * right    + ff(right,    sideS);
        double corrR = rotP  * (rotation * MAX_ROT_VEL  - curRot)  + rotV  * rotation + ff(rotation, rotS);

        driveRaw(corrF, corrS, corrR);
    }

    // =====================================================================
    // Каскад: ошибка позиции → желаемая скорость → driveVel.
    // Цель: (x, y) в метрах, yaw в радианах, ПРОТИВ ЧАСОВОЙ (как у Pinpoint).
    // true — когда в пределах posTol/yawTol.
    // =====================================================================
    public boolean goToPoint(double targetX, double targetY, double targetYawCCW) {
        requirePinpoint();
        Pose2D pose = pinpoint.getPosition();
        double curX   = pose.getX(DistanceUnit.METER);
        double curY   = pose.getY(DistanceUnit.METER);
        double curYaw = pose.getHeading(AngleUnit.RADIANS);   // CCW+

        double exW  = targetX - curX;
        double eyW  = targetY - curY;
        double eYaw = normalizeAngle(targetYawCCW - curYaw);  // >0 = нужно CCW

        // мировая ошибка → локальный фрейм {forward, left}
        double[] loc = rotateVector(exW, eyW, -curYaw);
        double eFwd  =  loc[0];
        double eSide = -loc[1];   // driveVel ждёт "вправо"

        // КЛЮЧЕВОЕ: driveVel.rotation > 0 = CW, а eYaw > 0 = CCW → инверсия.
        double vFwd  =  posP * eFwd;
        double vSide =  posP * eSide;
        double vRot  = -yawP * eYaw;

        driveVel(
                clamp(vFwd  / MAX_FWD_VEL,  -1, 1),
                clamp(vSide / MAX_SIDE_VEL, -1, 1),
                clamp(vRot  / MAX_ROT_VEL,  -1, 1));

        return Math.hypot(exW, eyW) < posTol && Math.abs(eYaw) < yawTol;
    }

    public double distanceTo(double x, double y) {
        requirePinpoint();
        Pose2D p = pinpoint.getPosition();
        return Math.hypot(x - p.getX(DistanceUnit.METER),
                y - p.getY(DistanceUnit.METER));
    }

    public boolean atTarget(double x, double y, double yawCCW) {
        requirePinpoint();
        Pose2D p = pinpoint.getPosition();
        double dyaw = normalizeAngle(yawCCW - p.getHeading(AngleUnit.RADIANS));
        return Math.hypot(x - p.getX(DistanceUnit.METER),
                y - p.getY(DistanceUnit.METER)) < posTol
                && Math.abs(dyaw) < yawTol;
    }

    public void stop() {
        mRF.setPower(0); mLR.setPower(0); mLF.setPower(0); mRR.setPower(0);
    }

    // =====================================================================
    private void driveRaw(double forward, double right, double rotation) {
        double lf = forward + right - rotation;
        double lr = forward - right - rotation;
        double rf = forward - right + rotation;
        double rr = forward + right + rotation;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lr)),
                Math.max(Math.abs(rf), Math.abs(rr))));
//        if (max > 1.0) { lf /= max; lr /= max; rf /= max; rr /= max; }
        lf = clamp(lf, -1.0, 1.0);
        lr = clamp(lr, -1.0, 1.0);
        rf = clamp(rf, -1.0, 1.0);
        rr = clamp(rr, -1.0, 1.0);
        mLF.setPower(lf); mLR.setPower(lr); mRF.setPower(rf); mRR.setPower(rr);
    }

    private void requirePinpoint() {
        if (pinpoint == null) throw new IllegalStateException(
                "Movement: setPinpoint() не вызван");
    }

    /** Сглаженный FF: без разрыва signum(), иначе goToPoint дёргается у цели. */
    private static double ff(double v, double s) { return s * Math.tanh(v / 0.05); }

    private static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

    private static double normalizeAngle(double a) {
        while (a >  Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
