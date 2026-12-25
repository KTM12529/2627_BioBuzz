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
    private boolean flowerState = false;
    private boolean lastSquare = false;

    // ==================== ПОДСИСТЕМЫ ====================
    public final Movement movement;
    public final Shooter  shooter;

    // ==================== ЖЕЛЕЗО ========================
    public final Servo     intakeServo;
    public final DcMotorEx intakeMotor;

    public final Servo     locker;

    public final DcMotorEx sortingMotor;

    public final Servo     flowerServo;

    // ==================== КОНСТРУКТОР ===================
    public Robot(HardwareMap hardwareMap) {
        movement = new Movement(hardwareMap);
        movement.setPinpoint(hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"));

        shooter = new Shooter(hardwareMap);

        intakeServo  = hardwareMap.get(Servo.class,     "intake_servo");
        locker       = hardwareMap.get(Servo.class,     "locker");
        flowerServo  = hardwareMap.get(Servo.class,     "flower_servo");

        intakeMotor  = hardwareMap.get(DcMotorEx.class, "intake_motor");
        sortingMotor = hardwareMap.get(DcMotorEx.class, "sorting_motor");



        for (DcMotorEx m : new DcMotorEx[]{intakeMotor, sortingMotor}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }

        // безопасное стартовое состояние
        intakeOff();
        lock();
        shooter.stop();
        sortingOff();
        flowerOff();
    }

    // ====================== INTAKE ======================
    public void intakeOn()      { setIntakePower(-RobotConfig.intakeSpeed); }
    public void intakeReverse() { setIntakePower( RobotConfig.intakeSpeed); }
    public void intakeOff()     { setIntakePower(0); }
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

    public void setLocker(double pos) {
        locker.setPosition(pos);
    }

    // ====================== SORTING =====================
    // ====================== SORTING =====================
    public void sortingOn()      { setSortingPower( RobotConfig.sortingSpeed); }
    public void sortingOnSlow()      { setSortingPower( RobotConfig.slowsortingSpeed); }
    public void sortingReverse() { setSortingPower(-RobotConfig.sortingSpeed); }
    public void sortingOff()     { setSortingPower(0); }
    public void setSortingPower(double power) { sortingMotor.setPower(power); }

    // ====================== FLOWER ======================

    /*public void flowerOn() {
        flowerState = true;
        flowerServo.setPosition(0.3);
    }

    public void flowerOff() {
        flowerState = false;
        flowerServo.setPosition(0);
    }

    public void toggleFlower(boolean buttonPressed) {
        if (buttonPressed && !lastSquare) {
            flowerState = !flowerState;
            flowerServo.setPosition(flowerState ? 0.3 : 0);
        }

        lastSquare = buttonPressed;
    } */
    public void flowerOn() {
        flowerState = true;
        flowerServo.setPosition(0);
    }

    public void flowerOff() {
        flowerState = false;
        flowerServo.setPosition(0.2);
    }

    public void toggleFlower(boolean buttonPressed) {
        if (buttonPressed && !lastSquare) {
            flowerState = !flowerState;
            flowerServo.setPosition(flowerState ? 0.2 : 0);
        }

        lastSquare = buttonPressed;
    }

    public boolean getFlowerState() {
        return flowerState;
    }

    public double getFlowerPosition() {
        return flowerServo.getPosition();
    }





    // ==================== ОБЩЕЕ =========================
    public void stopAll() {
        movement.stop();
        intakeOff();
        shooter.stop();
        sortingOff();
    }
}

