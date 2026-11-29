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
 *  </ul>
 */
@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Full TeleOp", group = "TeleOp")
public class FullTeleOp extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private Robot robot;
    private final VelocityRamp ramp = new VelocityRamp();

    // ---- Состояния ----
    private boolean shooterOn = false;  // пока зажат LB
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
        boolean rtPressed = gamepad1.right_trigger > 0.5;

        // ================= INTAKE: RT = тоггл =================
        // Пока LB зажат — игнорируем RT, чтобы состояние «как было» сохранилось.
        if (!lbHeld && rtPressed && !prevRT) {
            intakeOn = !intakeOn;
        }
        prevRT = rtPressed;

        // ================= SHOOTER: LB = удержание =================
        if (lbHeld && !shooterOn) {
            robot.shooter.start();
            shooterOn = true;
        } else if (!lbHeld && shooterOn) {
            robot.shooter.stop();
            shooterOn = false;
        }

        if (shooterOn) robot.shooter.update();
        boolean ready = shooterOn && robot.shooter.reachedSpeed();

        // ================= INTAKE (выход) =================
        // LB форсирует intake вне зависимости от тоггла RT.
        if (lbHeld || intakeOn) {
            robot.intakeOn();
        } else {
            robot.intakeOff();
        }

        // ================= SORTING + LOCKER =================
        // Только когда LB зажат и шутер разогнался.
        if (lbHeld && ready) {
            robot.sortingOn();
            robot.unlock();
        } else {
            robot.sortingOff();
            robot.lock();
        }

        // ================= ТЕЛЕМЕТРИЯ =================
        telemetry.addData("Shooter", shooterOn ? "ON (LB held)" : "OFF");
        telemetry.addData("Shooter vel", "%.0f / %.0f",
                robot.shooter.getVelocity(), robot.shooter.getTargetVelocity());
        telemetry.addData("Ready", ready);
        telemetry.addData("Locker", (lbHeld && ready) ? "UNLOCK" : "LOCK");
        telemetry.addData("Intake (toggle RT)", intakeOn ? "ON" : "OFF");
        telemetry.addData("Intake (output)",    (lbHeld || intakeOn) ? "ON" : "OFF");
        telemetry.addData("Sorting", (lbHeld && ready) ? "ON" : "OFF");
    }

    @Override
    public void stop() {
        ramp.reset();
        robot.stopAll();
        robot.lock();
    }
}
