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
@Autonomous(name = "AutoShootParkCentric")
public class AutoShootParkCentric extends OpMode {

    ElapsedTime elapsedTime = new ElapsedTime();

    // ==================== ПАРАМЕТРЫ ====================
    public static double SHOOT_X   = 1.13    ;   // м
    public static double SHOOT_Y   = -0.362;   // м
    public static double SHOOT_YAW = 0.0;   // рад, CCW+

    public static double MID2_X    = -.106;   // м
    public static double MID2_Y    = -1.169;   // м
    public static double MID2_YAW  = 0.0;   // рад, CCW+

    public static double MID_X    = -.906;   // м
    public static double MID_Y    = -.969;   // м
    public static double MID_YAW  = 0.0;

    public static double timm_X    = -.590;   // м
    public static double timm_Y    = -1.487;   // м
    public static double timm_YAW  = -3.14;//

    public static double MID3_X    = -.376;   // м
    public static double MID3_Y    = -1.574;   // м
    public static double MID3_YAW  = -3.14;// рад, CCW+

    public static double PARK_X    = -0.542;   // м
    public static double PARK_Y    = -1.514;   // м
    public static double PARK_YAW  = 0.0;   // рад, CCW+

    public static double FWALL_X    = 1.150;   // м
    public static double FWALL_Y    = -1.550;   // м
    public static double FWALL_YAW  = -0.0;   // рад, CCW+

    public static double SHOOT2_X    = -1.13;   // м
    public static double SHOOT2_Y    = -0.455;   // м
    public static double SHOOT2_YAW  = -3.16;

    public static double FFLOWER1_X    = -.95;   // м
    public static double FFLOWER1_Y    = -0.725;   // м
    public static double FFLOWER1_YAW  = -3.14;

    public static double FFLOWER2_X    = 0.725;   // м
    public static double FFLOWER2_Y    = -1.100;   // м
    public static double FFLOWER2_YAW  = -1.57;

    /** Сколько секунд "стрелять" (intake + sorting + unlock) после разгона пушки. */
    public static double SHOOT_DURATION_SEC = 3.5;
    int SHOOTING = 0;

    // ==================== СОСТОЯНИЯ ====================
    private enum State {
        DRIVE_TO_SHOOT,
        SPIN_UP,
        SHOOTING,
        DRIVE_TO_MID,
        DRIVE_TO_PARK,
        DONE,
        DRIVE_TO_FWALL,
        DRIVE_TO_WALL,
        DRIVE_TO_SHOOT2,
        SPIN_UP2,
        SHOOTING2,
        DRIVE_TO_FFLOWER1,
        DRIVE_TO_FFLOWER2,
        DRIVE_TO_FLOWER,
        DRIVE_TO_FLOWER2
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
                    if (SHOOTING == 0) {
                        state = State.DRIVE_TO_FWALL;
                    }
                    if (SHOOTING == 2) {
                        elapsedTime.reset();
                        while (elapsedTime.milliseconds() < 600) {
                            robot.movement.driveVel(0,-0.20,0);
                        }
                        state = State.DRIVE_TO_MID;
                        SHOOTING = 3;
                    }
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
                    robot.movement.driveVel(0.15,0.20,0);
                }
                robot.movement.stop();
                elapsedTime.reset();
                while (elapsedTime.milliseconds() < 50) {
                    robot.sortingOnSlow();
                }
                robot.sortingOff();
                robot.intakeOff();
                state = State.DRIVE_TO_MID;
            }

            case DRIVE_TO_MID: {
                if (SHOOTING == 0) {
                    if (robot.movement.goToPoint(MID_X, MID_Y, MID_YAW)) {
                        state = State.DRIVE_TO_SHOOT2;
                    }
                    break;
                }
                else if (SHOOTING == 2) {
                    if (robot.movement.goToPoint(MID_X, MID_Y, MID_YAW)) {
                        robot.flowerOn();
                        state = State.DRIVE_TO_FFLOWER2;
                    }
                    break;
                }
                else if (SHOOTING == 3) {
                    if (robot.movement.goToPoint(MID2_X, MID2_Y, MID2_YAW)) {
                        state = State.DRIVE_TO_PARK;
                    }
                    break;
                }

            }

            case DRIVE_TO_SHOOT2: {
                if (robot.movement.goToPoint(SHOOT2_X, SHOOT2_Y, SHOOT2_YAW)) {
                    robot.shooter.start(RobotConfig.shooterPowerSlow);
                    robot.flowerOn();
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
                        state = State.DRIVE_TO_FFLOWER1;
                        SHOOTING = 1;
                    }
                    else if (SHOOTING == 1) {
                        SHOOTING = 2;
                        state = State.DRIVE_TO_MID;
                    }

                }
                break;
            }

            case DRIVE_TO_FFLOWER1: {
                if (robot.movement.goToPoint(FFLOWER1_X, FFLOWER1_Y, FFLOWER1_YAW)) {

                    state = State.DRIVE_TO_FLOWER;
                }
                break;
            }

            case DRIVE_TO_FFLOWER2: {
                if (robot.movement.goToPoint(FFLOWER2_X, FFLOWER2_Y, FFLOWER2_YAW)) {

                    state = State.DRIVE_TO_FLOWER2;
                }
                break;
            }

            case DRIVE_TO_FLOWER: {
                robot.intakeOn();
                elapsedTime.reset();
                while (elapsedTime.milliseconds() < 500) {
                    robot.movement.driveVel(0.125,0,0);
                }
                robot.movement.stop();
                while (elapsedTime.milliseconds() < 1900) {
                    robot.movement.driveVel(0.09,0,0);
                }
                robot.movement.stop();
                while (elapsedTime.milliseconds() < 500) {
                    robot.movement.driveVel(-0.05,0,0);
                }
                robot.intakeOff();
                if (SHOOTING == 0 || SHOOTING == 1) {
                    state = State.DRIVE_TO_SHOOT2;
                }

            }

            case DRIVE_TO_FLOWER2: {
                robot.intakeOn();
                elapsedTime.reset();
                while (elapsedTime.milliseconds() < 500) {
                    robot.movement.driveVel(0.125,-0.05,0);
                }
                robot.movement.stop();
                while (elapsedTime.milliseconds() < 1900) {
                    robot.movement.driveVel(0.05,-0.03,0);
                }
                robot.intakeOff();
                if (SHOOTING == 0 || SHOOTING == 1) {
                    state = State.DRIVE_TO_SHOOT2;
                }
                if (SHOOTING == 2) {
                    state = State.DRIVE_TO_SHOOT;
                }
            }

            case DRIVE_TO_PARK: {
                robot.flowerOff();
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