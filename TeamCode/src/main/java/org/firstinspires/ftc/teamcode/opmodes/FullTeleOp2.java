package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.CM_PER_INCH;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.INCH_PER_METER;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.driverDir;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.teleOpSpeed;
import static org.firstinspires.ftc.teamcode.misc.Util.applyControlFrame;
import static org.firstinspires.ftc.teamcode.misc.Util.rotateVector;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.misc.RobotConfig;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;
import org.firstinspires.ftc.teamcode.modules.Robot;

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
public class FullTeleOp2 extends OpMode {
    ElapsedTime elapsedTime = new ElapsedTime();

    private GoBildaPinpointDriver pinpoint;
    private Robot robot;
    private final VelocityRamp ramp = new VelocityRamp();

    // ---- Состояния обычного TeleOp ----
    private boolean shooterOn = false;
    private boolean intakeOn  = false;
    private boolean prevRT;

    public static double kl = 10;
    public static double kp = 2;
    public static double kq = 2;

    // ---- Состояния автономного оверрайда (X) ----
    private enum AutoOverride { DRIVING, SPINNING, SHOOTING }
    private AutoOverride autoOverride = null;   // null = обычный TeleOp
    double p;

    // ==================== ПАРАМЕТРЫ ====================
    public static double SHOOT_X1   = -.890;   // м
    public static double SHOOT_X2   = -.890;   // м
    public static double SHOOT_Y   = 0.00;   // м

        public static double CENTER_X   = -1.45169;   // м
    public static double CENTER_Y   = 0.2115;   // м
    public static double CENTER_YAW   = Math.PI;   // м

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        telemetry = FtcDashboard.getInstance().getTelemetry();
    }

    @Override
    public void start() {
    }

    public void resetPinpoint() {
        elapsedTime.reset();
        robot.movement.stop();
        while (elapsedTime.milliseconds() <500) {}
        robot.movement.resetPinpoint();
        Pose2D pos = new Pose2D(DistanceUnit.METER, CENTER_X, CENTER_Y, AngleUnit.RADIANS, CENTER_YAW);
        robot.movement.pinpoint.setPosition(pos);
    }

    public double getAimYaw() {
        Pose2D pose = robot.movement.getPose();
        double rx = pose.getX(DistanceUnit.METER), ry = pose.getY(DistanceUnit.METER);
        double dx1 = SHOOT_X1 - rx, dy1 = SHOOT_Y - ry;
        double dx2 = SHOOT_X2 - rx, dy2 = SHOOT_Y - ry;
        if(dx1*dx1 + dy1*dy1 < dx2*dx2 + dy2*dy2) {
            return Math.atan2(dy1, dx1) + Math.PI;
        } else {
            return Math.atan2(dy2, dx2) + Math.PI;
        }
    }

    private static void drawCircle(Canvas c, double[] t, String color) {
        c.setStroke(color);
        c.setFill(color);
        double toInch = 100.0 / CM_PER_INCH;
        c.fillCircle(t[0] * toInch, t[1] * toInch, 2.0);
    }

    private void draw(Pose2D pose) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas c = packet.fieldOverlay();

        double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
        double half = 22.5 / CM_PER_INCH;
        // Геометрический поворот углов квадрата — не зависит от режима управления.
        double[] r = rotateVector(half, half, pose.getHeading(AngleUnit.RADIANS));

        c.setStroke("#4488FF");
        c.fillPolygon(
                new double[]{x + r[0], x - r[1], x - r[0], x + r[1]},
                new double[]{y + r[1], y + r[0], y - r[1], y - r[0]});

        drawCircle(c, new double[]{SHOOT_X1*INCH_PER_METER, SHOOT_Y*INCH_PER_METER}, "#00FF00");
        drawCircle(c, new double[]{SHOOT_X2*INCH_PER_METER, SHOOT_Y*INCH_PER_METER}, "#FF8800");
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        FtcDashboard.getInstance().getTelemetry().addData("x", pose.getX(DistanceUnit.MM));
        FtcDashboard.getInstance().getTelemetry().addData("y", pose.getY(DistanceUnit.MM));
        FtcDashboard.getInstance().getTelemetry().addData("yaw", pose.getHeading(AngleUnit.DEGREES));
        FtcDashboard.getInstance().getTelemetry().update();
    }

    @Override
    public void loop() {


        // ================= ДВИЖЕНИЕ =================
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        draw(pose);

        if (gamepad1.triangle) {
            resetPinpoint();
        }

        double rawFwd = stick(-gamepad1.left_stick_y) * teleOpSpeed;
        double rawRgt = stick( gamepad1.left_stick_x) * teleOpSpeed;
        double rot    = stick( gamepad1.right_stick_x); //* teleOpSpeed;

        double robotDir = pose.getHeading(AngleUnit.RADIANS);
        double[] moved  = applyControlFrame(rawRgt, rawFwd, driverDir - robotDir);

        double[] v = ramp.update(moved[1], moved[0], rot);
        // ================= X — АВТОНОМНЫЙ ОВЕРРАЙД =================
//        if (gamepad1.x && (pinpoint.getPosY(DistanceUnit.MM) < 750 && pinpoint.getPosY(DistanceUnit.MM) > -750)) {
        if (gamepad1.x) {
            robot.movement.driveToYaw(v[0], v[1], getAimYaw());
        }
        else {
            robot.movement.driveVel(v[0], v[1], v[2], false);
        }
        /*if (gamepad1.a) {
            pinpoint.resetPosAndIMU();
        }*/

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
        } else {
            if (lbHeld && !shooterOn) {
                robot.shooter.start(RobotConfig.shooterPowerFast);
                shooterOn = true;
            } else if (!lbHeld && shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
            }
        }

        if (shooterOn) robot.shooter.update();
        boolean ready = shooterOn && robot.shooter.reachedSpeed();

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
        } else if (lbHeld && ready) {
            robot.sortingOn();
            robot.unlock();
        } else {
            robot.sortingOff();
            robot.lock();
        }

        robot.toggleFlower(gamepad1.dpad_up);

        telemetry.addData("Flower State",
                robot.getFlowerState() ? "ON" : "OFF");

        telemetry.addData("Flower Position",
                "%.2f", robot.getFlowerPosition());



        // ================= ТЕЛЕМЕТРИЯ =================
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
        telemetry.addData("y", pinpoint.getPosY(DistanceUnit.MM));
        telemetry.addData("x", pinpoint.getPosX(DistanceUnit.MM));
        telemetry.addData("burmalda", p * kq);
    }

    @Override
    public void stop() {
        ramp.reset();
        robot.stopAll();
        robot.lock();
    }
}
