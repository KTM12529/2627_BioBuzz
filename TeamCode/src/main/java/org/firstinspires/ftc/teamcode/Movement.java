package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Util.rotateVector;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Класс для управления Mecanum-базой робота.
 * Принимает три скорости: вперёд, вправо и угловую (поворот).
 */
@Config
public final class Movement {
    private final DcMotorEx motorLF;
    private final DcMotorEx motorLR;
    private final DcMotorEx motorRF;
    private final DcMotorEx motorRR;
    private GoBildaPinpointDriver pinpoint;
    public org.firstinspires.ftc.robotcore.external.Telemetry telemetry;

    // corr = P*err + V*target + S*sign(target)
    public static double fwdP  = 0.0002;
    public static double fwdV  = 1;
    public static double fwdS  = 0.04;

    public static double sideP = 0.0002;
    public static double sideV = 1;
    public static double sideS = 0.06;

    public static double rotP  = 0.00002;
    public static double rotV  = 1;
    public static double rotS  = 0.043;

    // Масштаб: вход [-1..1] превращается в [-MAX..MAX].
    public static double MAX_FWD_VEL  = 1.4;
    public static double MAX_SIDE_VEL = 1.4;
    public static double MAX_ROT_VEL  = 6;

    public Movement(DcMotorEx motorLF, DcMotorEx motorLR, DcMotorEx motorRF, DcMotorEx motorRR) {
        motorLF.setDirection(DcMotorEx.Direction.FORWARD);
        motorLR.setDirection(DcMotorEx.Direction.FORWARD);
        motorRF.setDirection(DcMotorEx.Direction.REVERSE);
        motorRR.setDirection(DcMotorEx.Direction.REVERSE);

        motorLF.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motorLR.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motorRF.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motorRR.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        this.motorLF = motorLF;
        this.motorLR = motorLR;
        this.motorRF = motorRF;
        this.motorRR = motorRR;
    }

    /** Устанавливает Pinpoint (обязательно для driveVel). */
    public void setPinpoint(GoBildaPinpointDriver pinpoint) {
        this.pinpoint = pinpoint;
    }

    public double avgV() {
        return (Math.abs(motorLF.getVelocity()) + Math.abs(motorLR.getVelocity())
                + Math.abs(motorRF.getVelocity()) + Math.abs(motorRR.getVelocity())) / 4.0;
    }

    public void drive(double forward, double right, double rotation) {
        double lf = forward + right - rotation;
        double lr = forward - right - rotation;
        double rf = forward - right + rotation;
        double rr = forward + right + rotation;

        double max = Math.max(1.0, Math.abs(lf));
        max = Math.max(max, Math.abs(lr));
        max = Math.max(max, Math.abs(rf));
        max = Math.max(max, Math.abs(rr));
        if (max > 1.0) {
            lf /= max; lr /= max; rf /= max; rr /= max;
        }

        motorLF.setPower(lf);
        motorLR.setPower(lr);
        motorRF.setPower(rf);
        motorRR.setPower(rr);
    }

    /**
     * Замкнутое управление по одометрии Pinpoint.
     * Вход: forward / right / rotation в диапазоне [-1..1].
     * Внутри:
     *   target = input * MAX_*_VEL
     *   power  = P*err + V*target + S*sign(target)
     *   drive(powerFwd, powerSide, powerRot)
     */
    public void driveVel(double forward, double right, double rotation) {
        if (pinpoint == null) {
            throw new IllegalStateException(
                    "Movement: pinpoint не установлен — вызовите setPinpoint() в init().");
        }

        // Переводим мировые скорости Pinpoint в локальные (вперёд/вправо робота).
        double[] local = rotateVector(
                pinpoint.getVelX(DistanceUnit.METER),
                pinpoint.getVelY(DistanceUnit.METER),
                -pinpoint.getHeading(AngleUnit.RADIANS)
        );
        double curFwd  = local[0];
        double curSide = -local[1];
        // Pinpoint: heading растёт против часовой. drive(): rotation>0 — по часовой.
        double curRot  = -pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        double tgtFwd  = forward  * MAX_FWD_VEL;
        double tgtSide = right    * MAX_SIDE_VEL;
        double tgtRot  = rotation * MAX_ROT_VEL;

        double corrFwd  = fwdP  * (tgtFwd  - curFwd)  + fwdV  * forward  + Math.signum(forward)  * fwdS;
        double corrSide = sideP * (tgtSide - curSide) + sideV * right + Math.signum(right) * sideS;
        double corrRot  = rotP  * (tgtRot  - curRot)  + rotV  * rotation  + Math.signum(rotation)  * rotS;

        telemetry.addData("FWD_SIGNAL", corrFwd);
        telemetry.addData("SID_SIGNAL", corrSide);
        telemetry.addData("ROT_SIGNAL", corrRot);

        drive(corrFwd, corrSide, corrRot);
    }

    public void stop() {
        motorLF.setPower(0);
        motorLR.setPower(0);
        motorRF.setPower(0);
        motorRR.setPower(0);
    }
}