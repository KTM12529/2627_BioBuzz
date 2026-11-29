package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.modules.Robot;

/**
 * Самое простое: едем вперёд на фиксированной мощности фиксированное время.
 */
@Config
@Autonomous(name = "Auto: Simple Forward")
public class SimpleAuto extends OpMode {

    // ==================== ПАРАМЕТРЫ ====================
    /** Мощность на моторы (0..1). */
    public static double DRIVE_POWER  = 0.5;

    /** Сколько секунд крутить моторы. */
    public static double DRIVE_TIME_S = 0.5;

    // ==================== СОСТОЯНИЯ ====================
    private enum State { DRIVE, DONE }

    // ==================== ЧЛЕНЫ ====================
    private Robot robot;
    private State state;
    private final ElapsedTime timer = new ElapsedTime();

    // ==================== INIT ====================
    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        state = State.DRIVE;

        telemetry.addLine("Simple Auto ready");
        telemetry.addData("power",  DRIVE_POWER);
        telemetry.addData("time_s", DRIVE_TIME_S);
        telemetry.update();
    }

    @Override
    public void init_loop() { }

    // ==================== START ====================
    @Override
    public void start() {
        state = State.DRIVE;
        timer.reset();
    }

    // ==================== LOOP ====================
    @Override
    public void loop() {
        switch (state) {

            // ---- 1. Крутим моторы вперёд -------------------------------
            case DRIVE: {
                if (timer.seconds() >= DRIVE_TIME_S) {
                    robot.movement.stop();
                    state = State.DONE;
                } else {
                    robot.movement.driveRaw(DRIVE_POWER, 0, 0, false);
                }
                break;
            }

            // ---- 2. Стоим -----------------------------------------------
            case DONE: {
                robot.movement.stop();
                break;
            }
        }

        // ==================== ТЕЛЕМЕТРИЯ ====================
        telemetry.addData("state", state);
        telemetry.addData("t",     timer.seconds());
    }

    // ==================== STOP ====================
    @Override
    public void stop() {
        robot.stopAll();
    }
}
