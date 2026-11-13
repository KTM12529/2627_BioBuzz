package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "Device test", group = "Test")
public class DeviceTest extends OpMode {

    // Серво: позиция в градусах (0..1800 = 5 оборотов)
    public static double intakeServoPos = 0;  // 0: up; 170: down
    public static double lockerLPos = 0;  // 0: lock; 180: unlock
    public static double lockerRPos = 0;
    public static double flowerServoPos = 0;  // 385: down; 0: up

    // Моторы: мощность -1.0..1.0
    // poshka = shooter
    public static double poshkaPower = 0;  // -x [REVERSE]
    public static double poshka2Power = 0;  // x
    public static double intakeMotorPower = 0;  // on: 0.5; off: 0
    public static double sortingMotorPower = 0;  // on: -0.3 [REVERSE]; off: 0

    private static final double SERVO_RANGE_DEG = 5.0 * 360.0; // 1800°

    Servo intakeServo, lockerL, lockerR, flowerServo;
    DcMotorEx poshka, poshka2, intakeMotor, sortingMotor;

    @Override
    public void init() {
        intakeServo  = hardwareMap.get(Servo.class,      "intake_servo");
        lockerL      = hardwareMap.get(Servo.class,      "locker_l");
        lockerR      = hardwareMap.get(Servo.class,      "locker_r");
        flowerServo  = hardwareMap.get(Servo.class,  "flower_servo");

        poshka       = hardwareMap.get(DcMotorEx.class,  "poshka");
        poshka2      = hardwareMap.get(DcMotorEx.class,  "poshka2");
        intakeMotor  = hardwareMap.get(DcMotorEx.class,  "intake_motor");
        sortingMotor = hardwareMap.get(DcMotorEx.class,  "sorting_motor");

        for (DcMotorEx m : new DcMotorEx[]{poshka, poshka2, intakeMotor, sortingMotor}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
    }

    @Override
    public void loop() {
        intakeServo.setPosition(intakeServoPos / SERVO_RANGE_DEG);
        lockerL.setPosition(lockerLPos / SERVO_RANGE_DEG);
        lockerR.setPosition(lockerRPos / SERVO_RANGE_DEG);
        flowerServo.setPosition(flowerServoPos / SERVO_RANGE_DEG);

        poshka.setPower(poshkaPower);
        poshka2.setPower(poshka2Power);
        intakeMotor.setPower(intakeMotorPower);
        sortingMotor.setPower(sortingMotorPower);
    }
}