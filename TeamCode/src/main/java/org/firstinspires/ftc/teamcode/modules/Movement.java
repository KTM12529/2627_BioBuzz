package org.firstinspires.ftc.teamcode.modules;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.PINPOINT_RESOLUTION;
import static org.firstinspires.ftc.teamcode.misc.Util.normalizeAngle;
import static org.firstinspires.ftc.teamcode.misc.Util.rotateVector;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Config
public final class Movement {
    private final DcMotorEx mLF, mLR, mRF, mRR;
    public GoBildaPinpointDriver pinpoint;

    // =====================================================================
    // Velocity PID (внутри driveVel). Вход [-1..1] → м/с через MAX_*_VEL.
    // P обязательно остаётся (используется в телеопе).
    // I/D по умолчанию 0 — включаются в автономе при желании.
    // =====================================================================
    public static double fwdP  = 0.5,  fwdI  = 0.0, fwdD  = 0.0, fwdV  = 1.0, fwdS  = 0.04;
    public static double sideP = 0.5,  sideI = 0.0, sideD = 0.0, sideV = 1.0, sideS = 0.06;
    public static double rotP  = 0.05, rotI  = 0.0, rotD  = 0.0, rotV  = 1.0, rotS  = 0.043;

    // Anti-windup интегратора скорости (в м/с и рад/с)
    public static double maxIntFwd  = 0.5;
    public static double maxIntSide = 0.5;
    public static double maxIntRot  = 1.0;

    // Состояние velocity PID
    private double fwdErrInt = 0, fwdErrPrev = 0;
    private double sideErrInt = 0, sideErrPrev = 0;
    private double rotErrInt = 0, rotErrPrev = 0;

    // Масштабы: [-1..1] → м/с, м/с, рад/с
    public static double MAX_FWD_VEL  = 1.4;
    public static double MAX_SIDE_VEL = 1.4;
    public static double MAX_ROT_VEL  = 6.0;

    // =====================================================================
    // Позиционный контур (в goToPoint): только P.
    // Скорость отслеживается velocity-PID внутри driveVel.
    // =====================================================================
    public static double posP   = 3.0;
    public static double yawP   = 4.0;
    public static double posTol = 0.05;
    public static double yawTol = Math.toRadians(3.5);
    public static boolean normalizeWheels = true;

    // Автоматически обновлять Pinpoint в начале goToPoint / driveToYaw.
    // Поставь false, если уже вызываешь updatePinpoint() в своём цикле.
    public static boolean autoUpdatePinpoint = true;

    // Deprecated — оставлено для совместимости с дашбордом. Не используется.
    @Deprecated public static double kd = 0.0;
    @Deprecated public static double kl = 100.0;

    public Movement(HardwareMap hardwareMap) {
        mLF = hardwareMap.get(DcMotorEx.class, "motor_lf");
        mLR = hardwareMap.get(DcMotorEx.class, "motor_lr");
        mRF = hardwareMap.get(DcMotorEx.class, "motor_rf");
        mRR = hardwareMap.get(DcMotorEx.class, "motor_rr");
        mLF.setDirection(DcMotorEx.Direction.REVERSE);
        mLR.setDirection(DcMotorEx.Direction.REVERSE);
        mRF.setDirection(DcMotorEx.Direction.FORWARD);
        mRR.setDirection(DcMotorEx.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{mLF, mLR, mRF, mRR}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        }
    }

    public void setPinpoint(GoBildaPinpointDriver pinpoint) {
        this.pinpoint = pinpoint;
        pinpoint.setOffsets(-100, 0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(PINPOINT_RESOLUTION, DistanceUnit.MM);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
    }

    public Pose2D getPose() { requirePinpoint(); return pinpoint.getPosition(); }

    public void resetPinpoint() { requirePinpoint(); pinpoint.resetPosAndIMU(); }
    public void updatePinpoint() { requirePinpoint(); pinpoint.update(); }

    /** Сброс интеграторов скорости. Полезно в начале автонома. */
    public void resetVelocityPID() {
        fwdErrInt = sideErrInt = rotErrInt = 0;
        fwdErrPrev = sideErrPrev = rotErrPrev = 0;
    }

    // =====================================================================
    // driveVel: velocity PID по ошибке скорости.
    // Вход forward/right/rotation ∈ [-1..1], rotation > 0 = CW.
    // =====================================================================
    public void driveVel(double forward, double right, double rotation, boolean normalize) {
        requirePinpoint();

        // Текущая скорость в локальной СК робота
        double[] loc = rotateVector(
                pinpoint.getVelX(DistanceUnit.METER),
                pinpoint.getVelY(DistanceUnit.METER),
                -pinpoint.getHeading(AngleUnit.RADIANS));
        double curFwd  =  loc[0];
        double curSide = -loc[1];
        double curRot  = -pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS); // CW+

        // Желаемые скорости
        double setFwd  = forward  * MAX_FWD_VEL;
        double setSide = right    * MAX_SIDE_VEL;
        double setRot  = rotation * MAX_ROT_VEL;

        // Ошибки скорости
        double errF = setFwd  - curFwd;
        double errS = setSide - curSide;
        double errR = setRot  - curRot;

        // Интеграл с ограничением
        fwdErrInt  = clamp(fwdErrInt  + errF, -maxIntFwd,  maxIntFwd);
        sideErrInt = clamp(sideErrInt + errS, -maxIntSide, maxIntSide);
        rotErrInt  = clamp(rotErrInt  + errR, maxIntRot,  -maxIntRot);

        // Производная по ошибке скорости
        double dF = errF - fwdErrPrev;
        double dS = errS - sideErrPrev;
        double dR = errR - rotErrPrev;
        fwdErrPrev  = errF;
        sideErrPrev = errS;
        rotErrPrev  = errR;

        // PID + FF
        double corrF = fwdP  * errF + fwdI  * fwdErrInt  + fwdD  * dF + fwdV  * forward  + ff(forward,  fwdS);
        double corrS = sideP * errS + sideI * sideErrInt + sideD * dS + sideV * right    + ff(right,    sideS);
        double corrR = rotP  * errR + rotI  * rotErrInt  + rotD  * dR + rotV  * rotation + ff(rotation, rotS);

        driveRaw(corrF, corrS, corrR, normalize);
    }

    public void driveVel(double forward, double right, double rotation) {
        driveVel(forward, right, rotation, normalizeWheels);
    }

    // =====================================================================
    // goToPoint: позиционный P → желаемая скорость → driveVel.
    // Цель: (x, y) в метрах, yaw в радианах, CCW+.
    // =====================================================================
    public boolean goToPoint(double targetX, double targetY, double targetYawCCW) {
        requirePinpoint();
        if (autoUpdatePinpoint) pinpoint.update();

        Pose2D pose = pinpoint.getPosition();
        double curX   = pose.getX(DistanceUnit.METER);
        double curY   = pose.getY(DistanceUnit.METER);
        double curYaw = pose.getHeading(AngleUnit.RADIANS);

        double exW  = targetX - curX;
        double eyW  = targetY - curY;
        double eYaw = normalizeAngle(targetYawCCW - curYaw);  // >0 = нужно CCW

        // Мировая ошибка → локальный фрейм {forward, left}
        double[] loc = rotateVector(exW, eyW, -curYaw);
        double eFwd  =  loc[0];
        double eSide = -loc[1];   // driveVel ждёт "вправо"

        // Позиционный P: ошибка (м) → желаемая скорость (м/с)
        double vFwd  =  posP * eFwd;
        double vSide =  posP * eSide;
        // driveVel.rotation > 0 = CW, а eYaw > 0 = CCW → инверсия
        double vRot  = -yawP * eYaw;

        driveVel(
                clamp(vFwd  / MAX_FWD_VEL,  -1, 1),
                clamp(vSide / MAX_SIDE_VEL, -1, 1),
                clamp(vRot  / MAX_ROT_VEL,  -1, 1),
                false);

        return atTarget(targetX, targetY, targetYawCCW);
    }

    public boolean driveToYaw(double forward, double right, double targetYawCCW) {
        requirePinpoint();
        if (autoUpdatePinpoint) pinpoint.update();

        Pose2D pose = pinpoint.getPosition();
        double curYaw = pose.getHeading(AngleUnit.RADIANS);
        double eYaw = normalizeAngle(targetYawCCW - curYaw);

        double vRot = -yawP * eYaw;
        driveVel(forward, right, clamp(vRot / MAX_ROT_VEL, -1, 1), true);

        double dyaw = normalizeAngle(targetYawCCW - pinpoint.getPosition().getHeading(AngleUnit.RADIANS));
        return Math.abs(dyaw) < yawTol;
    }

    public boolean driveToYaw(double targetYawCCW) {
        return driveToYaw(0, 0, targetYawCCW);
    }

    public double distanceTo(double x, double y) {
        requirePinpoint();
        Pose2D p = pinpoint.getPosition();
        return Math.hypot(x - p.getX(DistanceUnit.METER),
                y - p.getY(DistanceUnit.METER));
    }

    public boolean atTarget(double x, double y, double yawCCW) {
        if (distanceTo(x, y) >= posTol) return false;
        double dyaw = normalizeAngle(yawCCW - pinpoint.getPosition().getHeading(AngleUnit.RADIANS));
        return Math.abs(dyaw) < yawTol;
    }

    public void stop() {
        mRF.setPower(0); mLR.setPower(0); mLF.setPower(0); mRR.setPower(0);
    }

    // =====================================================================
    public void driveRaw(double forward, double right, double rotation, boolean normalize) {
        rotation = -rotation;  // конвенция: rotation > 0 = CW
        double lf = forward + right - rotation;
        double lr = forward - right - rotation;
        double rf = forward - right + rotation;
        double rr = forward + right + rotation;

        if (normalize) {
            double max = Math.max(
                    Math.max(Math.abs(lf), Math.abs(lr)),
                    Math.max(Math.abs(rf), Math.abs(rr)));
            if (max > 1.0) {
                lf /= max; lr /= max; rf /= max; rr /= max;
            }
        } else {
            lf = clamp(lf, -1.0, 1.0);
            lr = clamp(lr, -1.0, 1.0);
            rf = clamp(rf, -1.0, 1.0);
            rr = clamp(rr, -1.0, 1.0);
        }

        mLF.setPower(lf); mLR.setPower(lr); mRF.setPower(rf); mRR.setPower(rr);
    }

    private void requirePinpoint() {
        if (pinpoint == null) throw new IllegalStateException(
                "Movement: setPinpoint() не вызван");
    }

    /** Сглаженный FF: без разрыва signum(), иначе goToPoint дёргается у цели. */
    private static double ff(double v, double s) { return s * Math.tanh(v / 0.05); }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}