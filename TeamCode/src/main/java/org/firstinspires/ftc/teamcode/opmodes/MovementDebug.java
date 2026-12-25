package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.misc.Util.applyControlFrame;
import static org.firstinspires.ftc.teamcode.misc.Util.rotateVector;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.modules.Movement;
import org.firstinspires.ftc.teamcode.modules.Robot;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;

/**
 * Отладочный TeleOp для проверки движения робота с геймпада Xbox.
 * Кнопки X/B запоминают точки, удержание X/B ведёт робота в соответствующие точки,
 * A/Y очищают точки.
 * При ALTERNATE = true (установить в FTC Dashboard), робот чередует эти точки с периодом SWAP_PERIOD_SEC.
 *
 * Тип управления (field-centric / robot-centric) задаётся флагом RobotConfig.fieldCentric.
 */
@Config
@TeleOp(name = "Movement debug", group = "Debug")
public class MovementDebug extends OpMode {


    // start pos: [-1507, 413, 180]

    public static boolean alternate = false;
    public static double swapPeriodSec = 4.0;

    private enum Mode { MANUAL, HOLD_X, HOLD_O, ALT }

    private GoBildaPinpointDriver pinpoint;
    private Movement movement;
    private Robot robot;
    private final VelocityRamp ramp = new VelocityRamp();

    /** [0] = X, [1] = O; null = не задана. {x, y, yawCCW} в метрах/радианах. */
    private final double[][] slots = new double[2][];

    private final Edge eX = new Edge(), eB = new Edge(), eA = new Edge(),
            eY = new Edge();

    @Override
    public void init() {
        movement = new Movement(hardwareMap);
        robot = new Robot(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        movement.setPinpoint(pinpoint);
        robot.movement.resetPinpoint();
    }

    @Override
    public void loop() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        double rawFwd = stick(-gamepad1.left_stick_y) * teleOpSpeed;
        double rawRgt = stick( gamepad1.left_stick_x) * teleOpSpeed;
        double rot    = stick( gamepad1.right_stick_x) * teleOpSpeed;
        boolean rawManual = rawFwd != 0 || rawRgt != 0 || rot != 0;

        if (eX.pop(gamepad1.x) && slots[0] == null) slots[0] = snapshot();
        if (eA.pop(gamepad1.a))                     slots[0] = null;
        if (eB.pop(gamepad1.b) && slots[1] == null) slots[1] = snapshot();
        if (eY.pop(gamepad1.y))                     slots[1] = null;

        boolean has0 = slots[0] != null, has1 = slots[1] != null;
        int altIdx = (int)(getRuntime() / swapPeriodSec) & 1;

        Mode m = rawManual                     ? Mode.MANUAL
                : gamepad1.x && has0           ? Mode.HOLD_X
                : gamepad1.b && has1           ? Mode.HOLD_O
                : alternate && has0 && has1    ? Mode.ALT
                :                                Mode.MANUAL;

        // field-centric → поворот на (driverDir - robotDir);
        // robot-centric → вектор без изменений.
        double robotDir = pose.getHeading(AngleUnit.RADIANS);
        double[] moved  = applyControlFrame(rawRgt, rawFwd, driverDir - robotDir);

        double[] tgt = targetFor(m, altIdx);
        if (tgt == null) {
            double[] v = ramp.update(moved[1], moved[0], rot);
            movement.driveVel(v[0], v[1], v[2]);
        } else {
            ramp.reset();
            movement.goToPoint(tgt[0], tgt[1], tgt[2]);
        }

        draw(pose);
    }

    private double[] targetFor(Mode m, int altIdx) {
        if (m == Mode.HOLD_X) return slots[0];
        if (m == Mode.HOLD_O) return slots[1];
        if (m == Mode.ALT)    return slots[altIdx];
        return null;
    }

    @Override
    public void stop() {
        ramp.reset();
        movement.stop();
    }

    // =====================================================================

    private double[] snapshot() {
        Pose2D p = movement.getPose();
        return new double[]{
                p.getX(DistanceUnit.METER),
                p.getY(DistanceUnit.METER),
                p.getHeading(AngleUnit.RADIANS)
        };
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

        if (slots[0] != null) drawCircle(c, slots[0], "#00FF00");
        if (slots[1] != null) drawCircle(c, slots[1], "#FF8800");
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        FtcDashboard.getInstance().getTelemetry().addData("x", pose.getX(DistanceUnit.MM));
        FtcDashboard.getInstance().getTelemetry().addData("y", pose.getY(DistanceUnit.MM));
        FtcDashboard.getInstance().getTelemetry().addData("yaw", pose.getHeading(AngleUnit.DEGREES));
        FtcDashboard.getInstance().getTelemetry().update();
    }

    private static void drawCircle(Canvas c, double[] t, String color) {
        c.setStroke(color);
        c.setFill(color);
        double toInch = 100.0 / CM_PER_INCH;
        c.fillCircle(t[0] * toInch, t[1] * toInch, 2.0);
    }

    private static final class Edge {
        private boolean last;
        boolean pop(boolean now) { boolean r = now && !last; last = now; return r; }
    }
}
