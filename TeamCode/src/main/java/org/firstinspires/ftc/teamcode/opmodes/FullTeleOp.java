package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.driverDir;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.teleOpSpeed;
import static org.firstinspires.ftc.teamcode.misc.Util.applyControlFrame;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.misc.RobotConfig;
import org.firstinspires.ftc.teamcode.modules.Robot;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;

/**
 * TeleOp:
 *  <ul>
 *    <li>стики — движение;</li>
 *    <li>RT — тоггл intake (пока LB зажат — RT игнорируется);</li>
 *    <li>LB (удержание) — запускает shooter + принудительно intake;
 *        когда шутер разогнался — включает sorting и unlock;
 *        при отпускании — shooter/sorting выключаются, locker блокируется,
 *        intake возвращается в состояние тоггла RT.</li>
 *    <li>LT (удержание) — АБСОЛЮТНЫЙ оверрайд:
 *        intake REV, sorting REV, locker UNLOCK, shooter OFF.
 *        При отпускании — всё возвращается в нормальное состояние
 *        (с учётом того, что LB/RT-тоггл могут быть активны).</li>
 *  </ul>
 */
@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Full TeleOp", group = "TeleOp")
public class FullTeleOp extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private Robot robot;
    private final VelocityRamp ramp = new VelocityRamp();

    // ---- Состояния ----
    private boolean shooterOn = false;  // пока зажат LB (и не перебит LT)
    private boolean intakeOn  = false;  // тоггл RT

    // ---- Предыдущее состояние RT для фронта ----
    private boolean prevRT;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);   // intake OFF, локеры LOCK, shooter OFF
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        // ================= ДВИЖЕНИЕ =================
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
        // Игнорируем RT, пока зажат LB или LT — чтобы состояние тоггла
        // не дёргалось во время оверрайдов.
        if (!lbHeld && !ltHeld && rtPressed && !prevRT) {
            intakeOn = !intakeOn;
        }
        prevRT = rtPressed;

        // ================= SHOOTER: LB = удержание, LT = принудительный стоп =================
        if (ltHeld) {
            // LT перебивает LB: глушим шутер. Если отпустить LT, а LB всё ещё
            // зажат — на следующей итерации шутер снова стартует и разгоняется.
            if (shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
            }
        } else {
            if (lbHeld && !shooterOn) {
                robot.shooter.start(RobotConfig.shooterPowerFast);   // ← fast в телеопе
                shooterOn = true;
            } else if (!lbHeld && shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
            }
        }

        if (shooterOn) robot.shooter.update();
        boolean ready = shooterOn && robot.shooter.reachedSpeed();

        // ================= INTAKE (выход) =================
        // LT — абсолютный оверрайд (назад), иначе приоритет LB → RT-тоггл → OFF.
        if (ltHeld) {
            robot.intakeReverse();
        } else if (lbHeld || intakeOn) {
            robot.intakeOn();
        } else {
            robot.intakeOff();
        }

        // ================= SORTING + LOCKER =================
        // LT: sorting REV + locker UNLOCK.
        // Иначе: только когда LB зажат и шутер разогнался → sorting FWD + UNLOCK.
        if (ltHeld) {
            robot.sortingReverse();
            robot.unlock();
        } else if (lbHeld && ready) {
            robot.sortingOn();
            robot.unlock();
        } else {
            robot.sortingOff();
            robot.lock();
        }

        // ================= ТЕЛЕМЕТРИЯ =================
        telemetry.addData("Shooter", shooterOn ? "ON (LB held)"
                : (ltHeld ? "OFF (LT override)" : "OFF"));
        telemetry.addData("Shooter vel", "%.0f / %.0f",
                robot.shooter.getVelocity(), robot.shooter.getTargetVelocity());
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

    @Override
    public void stop() {
        ramp.reset();
        robot.stopAll();
        robot.lock();
    }
}