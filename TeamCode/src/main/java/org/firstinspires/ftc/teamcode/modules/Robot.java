package org.firstinspires.ftc.teamcode.modules;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.misc.RobotConfig;
import org.firstinspires.ftc.teamcode.modules.Movement;

/**
 * Обёртка над всеми системами робота:
 * <ul>
 *   <li>{@link #movement} — шасси (Pinpoint + колёса); доступ через {@code robot.movement}</li>
 *   <li>intake — серво подъёма + мотор втягивания</li>
 *   <li>shooter — два мотора-«пушки» ({@code poshka} и {@code poshka2}) в противоходе</li>
 *   <li>locker — два сервопривода замка, работают как один</li>
 *   <li>sorting — мотор сортировки</li>
 * </ul>
 *
 * Позиции и скорости по умолчанию берутся из {@link RobotConfig}.
 * Прямой доступ к железу — через публичные поля.
 */
public class Robot {

    // ==================== ПОДСИСТЕМЫ ====================
    public final Movement movement;

    // ==================== ЖЕЛЕЗО ========================
    public final Servo     intakeServo;
    public final DcMotorEx intakeMotor;

    public final DcMotorEx poshka;
    public final DcMotorEx poshka2;

    public final Servo     lockerL;
    public final Servo     lockerR;

    public final DcMotorEx sortingMotor;

    // ==================== КОНСТРУКТОР ===================

    public Robot(HardwareMap hardwareMap) {
        // --- движение: конструктор сам поднимает моторы, дальше задаём Pinpoint ---
        movement = new Movement(hardwareMap);
        movement.setPinpoint(hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"));

        // --- серво ---
        intakeServo  = hardwareMap.get(Servo.class,     "intake_servo");
        lockerL      = hardwareMap.get(Servo.class,     "locker_l");
        lockerR      = hardwareMap.get(Servo.class,     "locker_r");

        // --- моторы ---
        intakeMotor  = hardwareMap.get(DcMotorEx.class, "intake_motor");
        poshka       = hardwareMap.get(DcMotorEx.class, "poshka");
        poshka2      = hardwareMap.get(DcMotorEx.class, "poshka2");
        sortingMotor = hardwareMap.get(DcMotorEx.class, "sorting_motor");

        for (DcMotorEx m : new DcMotorEx[]{intakeMotor, poshka, poshka2, sortingMotor}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }

        // безопасное стартовое состояние
        intakeUp();
        intakeOff();
        lock();
        shooterOff();
        sortingOff();
    }

    // ====================== INTAKE ======================

    public void intakeUp()   { intakeServo.setPosition(RobotConfig.INTAKE_UP);   }
    public void intakeDown() { intakeServo.setPosition(RobotConfig.INTAKE_DOWN); }

    public void intakeOn()  { setIntakePower(RobotConfig.intakeSpeed); }
    public void intakeOff() { setIntakePower(0); }

    public void setIntakePower(double power) { intakeMotor.setPower(power); }

    // ====================== SHOOTER =====================

    /**
     * Запуск обоих «пушек» в противоходе (механизм-фляйвил).
     * poshka идёт с инвертированным знаком (как в {@code DeviceTest}: {@code -x [REVERSE]}),
     * poshka2 — с прямым.
     */
    public void shooterOn(double power) {
        poshka.setPower(-power);
        poshka2.setPower(power);
    }

    public void shooterOff() {
        poshka.setPower(0);
        poshka2.setPower(0);
    }

    // ====================== LOCKER ======================

    public void lock()   { setLocker(RobotConfig.LOCKER_LOCK);   }
    public void unlock() { setLocker(RobotConfig.LOCKER_UNLOCK); }

    /** Одинаковая позиция для обоих серво (0..1). */
    public void setLocker(double pos) {
        lockerL.setPosition(pos);
        lockerR.setPosition(pos);
    }

    /** Раздельные позиции — если сервоприводы стоят зеркально. */
    public void setLocker(double left, double right) {
        lockerL.setPosition(left);
        lockerR.setPosition(right);
    }

    // ====================== SORTING =====================

    public void sortingOn()  { setSortingPower(-RobotConfig.sortingSpeed); } // -0.3 — см. DeviceTest
    public void sortingOff() { setSortingPower(0); }

    public void setSortingPower(double power) { sortingMotor.setPower(power); }

    // ==================== ОБЩЕЕ =========================

    /** Заглушить всё (шасси + все моторы). */
    public void stopAll() {
        movement.stop();
        intakeOff();
        shooterOff();
        sortingOff();
    }
}