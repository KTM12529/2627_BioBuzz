package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.misc.RobotConfig;
import org.firstinspires.ftc.teamcode.modules.Robot;
import org.firstinspires.ftc.teamcode.modules.Shooter;

/**
 * Автоном (итеративный): доехать до точки стрельбы → раскрутить пушку →
 * пострелять N секунд → проехать через промежуточную точку → уехать в точку парковки.
 *
 * Параметры (через FTC Dashboard):
 *  - {@link #SHOOT_X}, {@link #SHOOT_Y}, {@link #SHOOT_YAW} — точка стрельбы (м, м, рад CCW+)
 *  - {@link #MID_X},   {@link #MID_Y},   {@link #MID_YAW}   — промежуточная точка
 *  - {@link #PARK_X},  {@link #PARK_Y},  {@link #PARK_YAW}  — точка парковки
 *  - {@link #SHOOT_DURATION_SEC} — сколько секунд крутить intake/sorting после раскрутки
 */
@Config
@Autonomous(name = "Auto: Shoot & Park")
public class AutoShootPark extends OpMode {

    // ==================== ПАРАМЕТРЫ ====================
    public static double SHOOT_X   = -.20;   // м
    public static double SHOOT_Y   = 0.0;   // м
    public static double SHOOT_YAW = 0.0;   // рад, CCW+

    public static double MID_X    = -.635;   // м
    public static double MID_Y    = -.855;   // м
    public static double MID_YAW  = 0.0;   // рад, CCW+

    public static double PARK_X    = -2.0;   // м
    public static double PARK_Y    = -1.176;   // м
    public static double PARK_YAW  = 0.0;   // рад, CCW+

    /** Сколько секунд "стрелять" (intake + sorting + unlock) после разгона пушки. */
    public static double SHOOT_DURATION_SEC = 5.0;

    // ==================== СОСТОЯНИЯ ====================
    private enum State {
        DRIVE_TO_SHOOT,
        SPIN_UP,
        SHOOTING,
        DRIVE_TO_MID,
        DRIVE_TO_PARK,
        DONE
    }

    // ==================== ЧЛЕНЫ ====================
    private Robot robot;
    private State state;
    private long  shootStartNs;

    // ==================== INIT ====================
    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        state = State.DRIVE_TO_SHOOT;
        shootStartNs = 0L;

        telemetry.addLine("Auto ready: Shoot & Park");
        telemetry.addData("SHOOT", "(%.2f, %.2f, %.2f)", SHOOT_X, SHOOT_Y, SHOOT_YAW);
        telemetry.addData("MID",   "(%.2f, %.2f, %.2f)", MID_X,   MID_Y,   MID_YAW);
        telemetry.addData("PARK",  "(%.2f, %.2f, %.2f)", PARK_X,  PARK_Y,  PARK_YAW);
        telemetry.addData("SHOOT_DURATION_SEC", SHOOT_DURATION_SEC);
        telemetry.update();
        robot.movement.resetPinpoint();
    }

    // ==================== INIT_LOOP ====================
    @Override
    public void init_loop() {
        // Ничего не делаем: ждём START. Параметры редактируются в Dashboard.
    }

    // ==================== START ====================
    @Override
    public void start() {
        // Сброс FSM на случай повторного запуска.
        state = State.DRIVE_TO_SHOOT;
        shootStartNs = 0L;
    }

    // ==================== LOOP ====================
    @Override
    public void loop() {

        // Контур скорости пушки должен тикать всегда, чтобы регулятор жил.
        robot.shooter.update();
        robot.movement.updatePinpoint();

        switch (state) {

            // ---- 1. Едем к точке стрельбы --------------------------------
            case DRIVE_TO_SHOOT: {
                if (robot.movement.goToPoint(SHOOT_X, SHOOT_Y, SHOOT_YAW)) {
                    robot.shooter.start(RobotConfig.shooterPowerSlow);     // начинаем раскрутку
                    state = State.SPIN_UP;
                }
                break;
            }

            // ---- 2. Ждём раскрутки, удерживая позицию --------------------
            case SPIN_UP: {
                // Удерживаем позицию — goToPoint можно гонять и в статике.
                robot.movement.goToPoint(SHOOT_X, SHOOT_Y, SHOOT_YAW);

                if (robot.shooter.reachedSpeed()) {
                    robot.intakeOn();
                    robot.sortingOn();
                    robot.unlock();
                    shootStartNs = System.nanoTime();
                    state = State.SHOOTING;
                }
                break;
            }

            // ---- 3. Стреляем заданное время ------------------------------
            case SHOOTING: {
                // Удерживаем позицию всё время стрельбы.
                robot.movement.goToPoint(SHOOT_X, SHOOT_Y, SHOOT_YAW);

                if (!robot.shooter.reachedSpeed()) {
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                } else {
                    robot.intakeOn();
                    robot.sortingOn();
                    robot.unlock();
                }

                double elapsedSec = (System.nanoTime() - shootStartNs) / 1e9;
                if (elapsedSec >= SHOOT_DURATION_SEC) {
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                    robot.shooter.stop();
                    state = State.DRIVE_TO_MID;
                }
                break;
            }

            // ---- 4. Едем к промежуточной точке ---------------------------
            case DRIVE_TO_MID: {
                if (robot.movement.goToPoint(MID_X, MID_Y, MID_YAW)) {
                    state = State.DRIVE_TO_PARK;
                }
                break;
            }

            // ---- 5. Едем к точке парковки --------------------------------
            case DRIVE_TO_PARK: {
                if (robot.movement.goToPoint(PARK_X, PARK_Y, PARK_YAW)) {
                    robot.movement.stop();
                    state = State.DONE;
                }
                break;
            }

            // ---- 6. Стоим ------------------------------------------------
            case DONE: {
                // Держим позицию, чтобы робот не уехал от толчка.
                robot.movement.goToPoint(PARK_X, PARK_Y, PARK_YAW);
                break;
            }
        }

        // ==================== ТЕЛЕМЕТРИЯ ====================
        telemetry.addData("state", state);
        telemetry.addData("pose",  robot.movement.getPose());
        telemetry.addData("shooter vel/target",
                "%.0f / %.0f",
                robot.shooter.getVelocity(),
                robot.shooter.getTargetVelocity());
        if (state == State.SHOOTING) {
            telemetry.addData("shoot elapsed",
                    "%.2f / %.2f s",
                    (System.nanoTime() - shootStartNs) / 1e9,
                    SHOOT_DURATION_SEC);
        }
    }

    // ==================== STOP ====================
    @Override
    public void stop() {
        robot.stopAll();
    }
}