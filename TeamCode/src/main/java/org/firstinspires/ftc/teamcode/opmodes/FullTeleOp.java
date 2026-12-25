package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.driverDir;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.teleOpSpeed;
import static org.firstinspires.ftc.teamcode.misc.Util.applyControlFrame;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.misc.RobotConfig;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;
import org.firstinspires.ftc.teamcode.modules.Robot;
import org.firstinspires.ftc.teamcode.modules.Shooter;

/**
 * TeleOp:
 *  <ul>
 *    <li>стики — движение;</li>
 *    <li>RT — тоггл intake (пока LB зажат — RT игнорируется);</li>
 *    <li>LB (удержание) — запускает shooter + принудительно intake;
 *        когда шутер разогнался — включает sorting и unlock;</li>
 *    <li>LT (удержание) — АБСОЛЮТНЫЙ оверрайд назад:</li>
 *    <li><b>X (удержание) — АВТОНОМНЫЙ ОВЕРРАЙД:</b> игнорирует всё,
 *        едет в точку стрельбы из {@link AutoShootPark}, раскручивает
 *        пушку на {@code RobotConfig.shooterPowerSlow} и стреляет
 *        (intake + sorting + unlock). При отпускании — стоп шутера,
 *        возврат в обычный TeleOp.</li>
 *  </ul>
 */
@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Full TeleOp", group = "TeleOp")
public class FullTeleOp extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private Robot robot;
    private final VelocityRamp ramp = new VelocityRamp();

    // ---- Состояния обычного TeleOp ----
    private boolean shooterOn = false;
    private boolean intakeOn  = false;
    //тест
    private boolean shootingReady = false;

    private boolean prevRT;

    // ---- Состояния автономного оверрайда (X) ----
    private enum AutoOverride { DRIVING, SPINNING, SHOOTING }
    private AutoOverride autoOverride = null;   // null = обычный TeleOp

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        telemetry = FtcDashboard.getInstance().getTelemetry();
        telemetry.addData("Flower", "OFF");
        telemetry.addData("Flower Position", 0);
        telemetry.update();
    }



    @Override
    public void start() {
    }

    @Override
    public void loop() {

        // ================= X — АВТОНОМНЫЙ ОВЕРРАЙД =================
        if (gamepad1.x) {
            robot.movement.resetPinpoint();
            return;   // весь остальной TeleOp игнорируется
        }
        if (gamepad1.a) {
            robot.movement.goToPoint(0,0,0);
            return;   // весь остальной TeleOp игнорируется
        }
        if (autoOverride != null) {
            // Только что отпустили X — возвращаемся в обычный TeleOp.
            // Дальше обычная логика LB/RT/LT сама восстановит приводы.
            robot.shooter.stop();
            shooterOn = false;
            ramp.reset();
            autoOverride = null;
        }

        // ================= ДВИЖЕНИЕ =================
        //единый источник обновления:
        robot.movement.updatePinpoint();
        //убрано 12 12 10 58pinpoint.update();

        Pose2D pose = pinpoint.getPosition();

        double rawFwd = stick(-gamepad1.left_stick_y) * teleOpSpeed;
        double rawRgt = stick( gamepad1.left_stick_x) * teleOpSpeed;
        double rot    = stick( gamepad1.right_stick_x) * teleOpSpeed;

        double robotDir = pose.getHeading(AngleUnit.RADIANS);
        double[] moved  = applyControlFrame(rawRgt, rawFwd, driverDir - robotDir);

        double[] v = ramp.update(moved[1], moved[0], rot);
        robot.movement.driveVel(v[0], v[1], v[2]);

        // ================= ЧТЕНИЕ КНОПОК =================
        boolean lbHeld    = gamepad1.left_bumper;
        boolean ltHeld    = gamepad1.left_trigger > 0.5;
        boolean rtPressed = gamepad1.right_trigger > 0.5;

        // ================= INTAKE: RT = тоггл =================
        if (!lbHeld && !ltHeld && rtPressed && !prevRT) {
            intakeOn = !intakeOn;
        }
        prevRT = rtPressed;

        // ================= SHOOTER: LB = удержание, LT = стоп =================
        if (ltHeld) {
            if (shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
            }
            shootingReady = false;
        } else {
            if (lbHeld && !shooterOn) {
                robot.shooter.start(RobotConfig.shooterPowerFast);
                shooterOn = true;
                shootingReady = false;
            } else if (!lbHeld && shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
                shootingReady = false;
            }
        }

        if (shooterOn) robot.shooter.update();

        boolean ready = shooterOn && robot.shooter.reachedSpeed();

        if (ready) {
            shootingReady = true;
        }

        // ================= INTAKE (выход) =================
        if (ltHeld) {
            robot.intakeReverse();
        } else if (lbHeld || intakeOn) {
            robot.intakeOn();
        } else {
            robot.intakeOff();
        }

        // ================= SORTING + LOCKER =================
        if (ltHeld) {
            robot.sortingReverse();
            robot.unlock();
        } else if (lbHeld && shootingReady) {
            robot.sortingOn();
            robot.unlock();
        } else {
            robot.sortingOff();
            robot.lock();
        }

        //servo flowers
// ================= FLOWER SERVO =================
        robot.toggleFlower(gamepad1.dpad_up);

        telemetry.addData("Flower State",
                robot.getFlowerState() ? "ON" : "OFF");

        telemetry.addData("Flower Position",
                "%.2f", robot.getFlowerPosition());

        // ================= ТЕЛЕМЕТРИЯ =================
        telemetry.addData("PinPoint", robot.movement.getPose());

        telemetry.addData("Shooter", shooterOn ? "ON (LB held)"
                : (ltHeld ? "OFF (LT override)" : "OFF"));

// --- 3 канала для графика: только когда идёт стрельба ---
        if (shooterOn) {
            double velocity  = robot.shooter.getVelocity();
            double targetVel = robot.shooter.getTargetVelocity();
            double threshold = robot.shooter.getThresholdVelocity();

            telemetry.addData("velocity",     velocity);
            telemetry.addData("targetVel",    targetVel);
            telemetry.addData("thresholdVel", threshold);

            // опционально: компактная строка для глаза
            telemetry.addData("Shooter vel/target/thr", "%.0f / %.0f / %.0f",
                    velocity, targetVel, threshold);
        }

        telemetry.addData("Ready", ready);
        telemetry.addData("Locker", (ltHeld || (lbHeld && ready)) ? "UNLOCK" : "LOCK");
        telemetry.addData("Intake (toggle RT)", intakeOn ? "ON" : "OFF");
        telemetry.addData("Intake (output)",
                ltHeld ? "REV (LT override)"
                        : ((lbHeld || intakeOn) ? "FWD" : "OFF"));
        telemetry.addData("Sorting",
                ltHeld ? "REV (LT override)"
                        : ((lbHeld && ready) ? "FWD" : "OFF"));
    }

    // ============================================================
    // X — автономный оверрайд (как AutoShootPark)
    // ============================================================
    private void runAutoShootOverride() {

        // ---- Вход в режим (первый кадр при зажатом X) ----
        if (autoOverride == null) {
            autoOverride = AutoOverride.DRIVING;
            robot.shooter.stop();
            shooterOn = false;
            ramp.reset();
        }

        // Синхронизируем edge-детект RT, чтобы при выходе не было фантомного тоггла.
        prevRT = gamepad1.right_trigger > 0.5;

        robot.movement.updatePinpoint();

        final double TX   = AutoShootPark.SHOOT_X;
        final double TY   = AutoShootPark.SHOOT_Y;
        final double TYAW = AutoShootPark.SHOOT_YAW;

        switch (autoOverride) {

            // 1. Едем к точке стрельбы
            case DRIVING: {
                if (robot.movement.goToPoint(TX, TY, TYAW)) {
                    robot.shooter.start(RobotConfig.shooterPowerSlow);
                    autoOverride = AutoOverride.SPINNING;
                }
                break;
            }

            // 2. Держим позицию, ждём раскрутки
            case SPINNING: {
                robot.movement.goToPoint(TX, TY, TYAW);
                robot.shooter.update();
                if (robot.shooter.reachedSpeed()) {
                    robot.intakeOn();
                    robot.sortingOn();
                    robot.unlock();
                    autoOverride = AutoOverride.SHOOTING;
                }
                break;
            }

            // 3. Стреляем, пока X зажат
            case SHOOTING: {
                robot.movement.goToPoint(TX, TY, TYAW);
                robot.shooter.update();
                if (robot.shooter.reachedSpeed()) {
                    robot.intakeOn();
                    robot.sortingOn();
                    robot.unlock();
                } else {
                    // просадка оборотов — сбрасываем подачу
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                }
                break;
            }
        }

        // ---- Телеметрия оверрайда ----
        telemetry.addLine("=== AUTO-SHOOT OVERRIDE (X held) ===");
        telemetry.addData("State", autoOverride);
        telemetry.addData("Target (m,m,rad)", "(%.2f, %.2f, %.2f)", TX, TY, TYAW);
        telemetry.addData("Pose", robot.movement.getPose());
        telemetry.addData("Shooter vel/target", "%.0f / %.0f",
                robot.shooter.getVelocity(), robot.shooter.getTargetVelocity());
        telemetry.addData("Ready", robot.shooter.reachedSpeed());
    }

    @Override
    public void stop() {
        ramp.reset();
        robot.stopAll();
        robot.lock();
    }
}
