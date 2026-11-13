package org.firstinspires.ftc.teamcode.modules;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.misc.RobotConfig;

/**
 * Обёртка над всеми системами робота:
 * <ul>
 *   <li>{@link #movement} — шасси</li>
 *   <li>{@link #shooter}  — фляйвил (посhka + poshka2, PID по скорости)</li>
 *   <li>intake, locker, sorting, flower — как раньше</li>
 * </ul>
 */
public class Robot {

    // ==================== ПОДСИСТЕМЫ ====================
    public final Movement movement;
    public final Shooter  shooter;

    // ==================== ЖЕЛЕЗО ========================
    public final Servo     intakeServo;
    public final DcMotorEx intakeMotor;

    public final Servo     lockerL;
    public final Servo     lockerR;

    public final DcMotorEx sortingMotor;

    public final Servo     flowerServo;

    // ==================== КОНСТРУКТОР ===================
    public Robot(HardwareMap hardwareMap) {
        movement = new Movement(hardwareMap);
        movement.setPinpoint(hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"));

        shooter = new Shooter(hardwareMap);

        intakeServo  = hardwareMap.get(Servo.class,     "intake_servo");
        lockerL      = hardwareMap.get(Servo.class,     "locker_l");
        lockerR      = hardwareMap.get(Servo.class,     "locker_r");
        flowerServo  = hardwareMap.get(Servo.class,     "flower_servo");

        intakeMotor  = hardwareMap.get(DcMotorEx.class, "intake_motor");
        sortingMotor = hardwareMap.get(DcMotorEx.class, "sorting_motor");

        for (DcMotorEx m : new DcMotorEx[]{intakeMotor, sortingMotor}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }

        // безопасное стартовое состояние
        intakeUp();
        intakeOff();
        lock();
        shooter.stop();
        sortingOff();
        flowerUp();
    }

    // ====================== INTAKE ======================
    public void intakeUp()   { intakeServo.setPosition(RobotConfig.INTAKE_UP);   }
    public void intakeDown() { intakeServo.setPosition(RobotConfig.INTAKE_DOWN); }
    public void intakeOn()   { setIntakePower(RobotConfig.intakeSpeed); }
    public void intakeOff()  { setIntakePower(0); }
    public void setIntakePower(double power) { intakeMotor.setPower(power); }

    // ====================== SHOOTER =====================
    // Управление — через robot.shooter:
    //   ручной режим : robot.shooter.setPower(p)
    //   PID-режим    : robot.shooter.setTargetVelocity(v); ... robot.shooter.update();
    //   интеграл     : robot.shooter.setIntegralEnabled(bool)
    //   телеметрия   : robot.shooter.getVelocity(), .atTarget()

    // ====================== LOCKER ======================
    public void lock()   { setLocker(RobotConfig.LOCKER_LOCK);   }
    public void unlock() { setLocker(RobotConfig.LOCKER_UNLOCK); }

    /** Одиночные блокировки — левая / правая независимо. */
    public void lockL()   { lockerL.setPosition(RobotConfig.LOCKER_LOCK);   }
    public void unlockL() { lockerL.setPosition(RobotConfig.LOCKER_UNLOCK); }
    public void lockR()   { lockerR.setPosition(RobotConfig.LOCKER_LOCK);   }
    public void unlockR() { lockerR.setPosition(RobotConfig.LOCKER_UNLOCK); }

    public void setLocker(double pos) {
        lockerL.setPosition(pos);
        lockerR.setPosition(pos);
    }
    public void setLocker(double left, double right) {
        lockerL.setPosition(left);
        lockerR.setPosition(right);
    }

    // ====================== SORTING =====================
    public void sortingOn()  { setSortingPower(-RobotConfig.sortingSpeed); }
    public void sortingOff() { setSortingPower(0); }
    public void setSortingPower(double power) { sortingMotor.setPower(power); }

    // ====================== FLOWER ======================
    public void flowerUp()   { flowerServo.setPosition(RobotConfig.FLOWER_UP);   }
    public void flowerDown() { flowerServo.setPosition(RobotConfig.FLOWER_DOWN); }
    public void setFlower(double pos) { flowerServo.setPosition(pos); }

    // ==================== ОБЩЕЕ =========================
    public void stopAll() {
        movement.stop();
        intakeOff();
        shooter.stop();
        sortingOff();
        flowerUp();
    }
}
