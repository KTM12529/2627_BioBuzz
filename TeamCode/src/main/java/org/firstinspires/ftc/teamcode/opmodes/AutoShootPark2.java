package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.CM_PER_INCH;
import static org.firstinspires.ftc.teamcode.misc.Util.rotateVector;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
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
@Autonomous(name = "Auto: Shoot & Park2")
public class AutoShootPark2 extends OpMode {

    ElapsedTime elapsedTime = new ElapsedTime();

    // ==================== ПАРАМЕТРЫ ====================
    public static double SHOOT_X   = -.20;   // м
    public static double SHOOT_Y   = -0.120;   // м
    public static double SHOOT_YAW = 0.0;   // рад, CCW+

    public static double MID_X    = -.635;   // м
    public static double MID_Y    = -.855;   // м
    public static double MID_YAW  = 0.0;   // рад, CCW+

    public static double MID2_X    = -2.313;   // м
    public static double MID2_Y    = -.722;   // м
    public static double MID2_YAW  = -0.0;   // рад, CCW+

    public static double PARK_X    = -2.0;   // м
    public static double PARK_Y    = -1.176;   // м
    public static double PARK_YAW  = 0.0;   // рад, CCW+

    public static double FWALL_X    = -0.332;   // м
    public static double FWALL_Y    = -1.250;   // м
    public static double FWALL_YAW  = -0.0;   // рад, CCW+

    public static double WALL_X    = -0.010;   // м
    public static double WALL_Y    = -1.207;   // м
    public static double WALL_YAW  = -0.0;

    public static double SHOOT2_X    = -2.560;   // м
    public static double SHOOT2_Y    = -0.140;   // м
    public static double SHOOT2_YAW  = -3.15;

    public static double FFLOWER_X    = -2.566;   // м
    public static double FFLOWER_Y    = -0.500;   // м
    public static double FFLOWER_YAW  = -3.1;

    public static double FLOWER_X    = -2.824;   // м
    public static double FLOWER_Y    = -0.447;   // м
    public static double FLOWER_YAW  = -3.1;

    public static double PARK2_X    = -2.568;   // м
    public static double PARK2_Y    = -1.284;   // м
    public static double PARK2_YAW  = -3.1;

    /** Сколько секунд "стрелять" (intake + sorting + unlock) после разгона пушки. */
    public static double SHOOT_DURATION_SEC = 3.5;
    int SHOOTING = 0;

    // ==================== СОСТОЯНИЯ ====================
    private enum State {
        DRIVE_TO_SHOOT,
        SPIN_UP,
        SHOOTING,
        DRIVE_TO_MID,
        DRIVE_TO_MID2,
        DRIVE_TO_PARK,
        DONE,
        DRIVE_TO_FWALL,
        DRIVE_TO_WALL,
        DRIVE_TO_SHOOT2,
        SPIN_UP2,
        SHOOTING2,
        DRIVE_TO_FFLOWER,
        DRIVE_TO_FLOWER,
        DRIVE_TO_PARK2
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

    private void draw(Pose2D pose) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas c = packet.fieldOverlay();

        double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
        double half = 22.5 / CM_PER_INCH;
        // Геометрический поворот углов квадрата — не зависит от режима управления.
        double[] r = rotateVector(half, half, pose.getHeading(AngleUnit.RADIANS));
        c.fillPolygon(
                new double[]{x + r[0], x - r[1], x - r[0], x + r[1]},
                new double[]{y + r[1], y + r[0], y - r[1], y - r[0]});
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        FtcDashboard.getInstance().getTelemetry().addData("x", pose.getX(DistanceUnit.MM));
        FtcDashboard.getInstance().getTelemetry().addData("y", pose.getY(DistanceUnit.MM));
        FtcDashboard.getInstance().getTelemetry().addData("yaw", pose.getHeading(AngleUnit.DEGREES));
        FtcDashboard.getInstance().getTelemetry().update();
    }

    // ==================== LOOP ====================
    @Override
    public void loop() {

        // Контур скорости пушки должен тикать всегда, чтобы регулятор жил.
        robot.shooter.update();
        robot.movement.updatePinpoint();
        Pose2D pose = robot.movement.getPose();
        draw(pose);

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
                    robot.sortingOnSlow();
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
                    robot.unlock();
                } else {
                    robot.intakeOn();
                    robot.sortingOnSlow();
                    robot.unlock();
                }

                double elapsedSec = (System.nanoTime() - shootStartNs) / 1e9;
                if (elapsedSec >= SHOOT_DURATION_SEC) {
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                    robot.shooter.stop();
                    state = State.DRIVE_TO_FWALL;
                }
                break;
            }

            case DRIVE_TO_FWALL: {
                if (robot.movement.goToPoint(FWALL_X, FWALL_Y, FWALL_YAW)) {
                    state = State.DRIVE_TO_WALL;
                }
                break;
            }

            case DRIVE_TO_WALL: {
                robot.intakeOn();
                elapsedTime.reset();
                while (elapsedTime.milliseconds() < 1800) {
                    robot.movement.driveVel(0.1,0.20,0);
                }
                robot.movement.stop();
                elapsedTime.reset();
                while (elapsedTime.milliseconds() < 50) {
                    robot.sortingOnSlow();
                }
                robot.sortingOff();
                robot.intakeOff();
                state = State.DRIVE_TO_MID2;
            }

            case DRIVE_TO_MID2: {
                if (robot.movement.goToPoint(MID2_X, MID2_Y, MID2_YAW)) {
                    state = State.DRIVE_TO_SHOOT2;
                }
                break;
            }

            case DRIVE_TO_SHOOT2: {
                if (robot.movement.goToPoint(SHOOT2_X, SHOOT2_Y, SHOOT2_YAW)) {
                    robot.shooter.start(RobotConfig.shooterPowerSlow);
                    state = State.SPIN_UP2;
                }
                break;
            }

            case SPIN_UP2: {
                // Удерживаем позицию — goToPoint можно гонять и в статике.
                robot.movement.goToPoint(SHOOT2_X, SHOOT2_Y, SHOOT2_YAW);

                if (robot.shooter.reachedSpeed()) {
                    robot.intakeOn();
                    robot.sortingOnSlow();
                    robot.unlock();
                    shootStartNs = System.nanoTime();
                    state = State.SHOOTING2;
                }
                break;
            }

            // ---- 3. Стреляем заданное время ------------------------------
            case SHOOTING2: {
                // Удерживаем позицию всё время стрельбы.
                robot.movement.goToPoint(SHOOT2_X, SHOOT2_Y, SHOOT2_YAW);

                if (!robot.shooter.reachedSpeed()) {
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.unlock();
                } else {
                    robot.intakeOn();
                    robot.sortingOnSlow();
                    robot.unlock();
                }

                double elapsedSec = (System.nanoTime() - shootStartNs) / 1e9;
                if (elapsedSec >= SHOOT_DURATION_SEC) {
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                    robot.shooter.stop();
                    if (SHOOTING == 0) {
                        state = State.DRIVE_TO_FFLOWER;
                        robot.flowerOn();
                        elapsedTime.reset();
                        while (elapsedTime.milliseconds() < 1400) {}
                        SHOOTING = 1;
                    }
                    else if (SHOOTING == 1) {
                        state = State.DRIVE_TO_PARK2;
                    }

                }
                break;
            }

            case DRIVE_TO_FFLOWER: {
                if (robot.movement.goToPoint(FFLOWER_X, FFLOWER_Y, FFLOWER_YAW)) {

                    state = State.DRIVE_TO_FLOWER;
                }
                break;
            }

            case DRIVE_TO_FLOWER: {
                robot.intakeOn();
                elapsedTime.reset();
                while (elapsedTime.milliseconds() < 700) {
                    robot.movement.driveVel(0.25,0,0);
                }
                robot.movement.stop();
                while (elapsedTime.milliseconds() < 1700) {
                    robot.movement.driveVel(0.10,0,0);
                }
                robot.intakeOff();
                state = State.DRIVE_TO_SHOOT2;
            }

            case DRIVE_TO_PARK2: {
                robot.flowerOff();
                if (robot.movement.goToPoint(PARK2_X, PARK2_Y, PARK2_YAW)) {
                    robot.movement.stop();
                    state = State.DONE;
                }
                break;
            }

            // ---- 6. Стоим ------------------------------------------------
            case DONE: {
                // Держим позицию, чтобы робот не уехал от толчка.
                robot.movement.goToPoint(PARK2_X, PARK2_Y, PARK2_YAW);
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