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
 * Обычный TeleOp: левый стик — движение, правый — поворот.
 */
@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Full TeleOp", group = "TeleOp")
public class FullTeleOp extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private Robot robot;
    private final VelocityRamp ramp = new VelocityRamp();

    // ---- Состояния ----
    private boolean shooterOn  = false;  // включается/выключается удержанием LB
    private boolean intakeOn   = false;  // переключается RB
    private boolean flowerDown = false;  // переключается X

    // ---- Предыдущее состояние кнопок для фронта ----
    private boolean prevRB;
    private boolean prevX;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);   // intake UP, локеры LOCK, shooter OFF, flower UP
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
    }

    @Override
    public void start() {
        // Матч начался — опускаем интейк (в init он был поднят).
        robot.intakeDown();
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

        // ================= ШУТЕР + ЛОКЕРЫ: LB = удержание =================
        boolean lbHeld = gamepad1.left_bumper;

        if (lbHeld) {
            if (!shooterOn) {
                robot.shooter.start();
                shooterOn = true;
            }
        } else {
            if (shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
            }
        }

        robot.shooter.update();

        boolean ready = robot.shooter.reachedSpeed();

        // Локеры разблокируются только пока LB удерживается и шутер разогнался.
        if (lbHeld && ready) {
            robot.unlockL();
            robot.unlockR();
        } else {
            robot.lockL();
            robot.lockR();
        }

        // ================= INTAKE: RB = переключение =================
        if (gamepad1.right_bumper && !prevRB) {
            if (intakeOn) {
                robot.intakeOff();
                robot.sortingOff();
                intakeOn = false;
            } else {
                robot.intakeOn();
                robot.sortingOn();
                intakeOn = true;
            }
        }
        prevRB = gamepad1.right_bumper;

        // ================= FLOWER: X = вверх/вниз =================
        if (gamepad1.x && !prevX) {
            flowerDown = !flowerDown;
            if (flowerDown) robot.flowerDown(); else robot.flowerUp();
        }
        prevX = gamepad1.x;

        // ================= ТЕЛЕМЕТРИЯ =================
        telemetry.addData("Shooter", shooterOn ? "ON (LB held)" : "OFF");
        telemetry.addData("Shooter vel", "%.0f / %.0f",
                robot.shooter.getVelocity(), robot.shooter.getTargetVelocity());
        telemetry.addData("Ready", ready);
        telemetry.addData("Locker L", (lbHeld && ready) ? "UNLOCK" : "LOCK");
        telemetry.addData("Locker R", (lbHeld && ready) ? "UNLOCK" : "LOCK");
        telemetry.addData("Intake motor", intakeOn ? "ON" : "OFF");
        telemetry.addData("Flower", flowerDown ? "DOWN" : "UP");
    }

    @Override
    public void stop() {
        ramp.reset();
        robot.stopAll();
        robot.lock();
    }
}
