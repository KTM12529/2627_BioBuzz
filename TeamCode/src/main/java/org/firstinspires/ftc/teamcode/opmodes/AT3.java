package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.Util.rotateVector;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Movement;

@Config
@TeleOp(name = "AutoTrial 3: hold-to-go", group = "Test")
public class AT3 extends OpMode {

    public static double DEADZONE = 0.05;
    public static double spd      = 0.7;

    /**
     * Позиция драйвера на поле, в дюймах (в той же системе координат, что и поле).
     * "Направление драйвера" (driverDir) считается динамически как atan2(robot - driver).
     */
    public static double driverX = 0.0;
    public static double driverY = 0.0;
    /** Радиус круга драйвера при отрисовке, дюймы. */
    public static double driverRadius = 6.0;

    public static boolean ALTERNATE       = false;
    public static double  SWAP_PERIOD_SEC = 4.0;

    public static boolean RAMP_ENABLE     = true;
    public static double  RAMP_TRANS_TIME = 0.15;
    public static double  RAMP_ROT_TIME   = 0.1;

    private enum Mode { MANUAL, RAMP_DOWN, HOLD_X, HOLD_O, ALT, IDLE }

    private GoBildaPinpointDriver pinpoint;
    private Movement movement;

    /** [0] = X, [1] = O; null = не задана. {x, y, yawCCW} в метрах/радианах. */
    private final double[][] slots = new double[2][];
    private final double[] prevVel = new double[3];

    private long prevNs;
    private final Edge eX = new Edge(), eB = new Edge(), eA = new Edge(),
            eY = new Edge(), eDU = new Edge(), eDD = new Edge();

    @Override
    public void init() {
        movement = new Movement(
                hardwareMap.get(DcMotorEx.class, MOTOR_LF),
                hardwareMap.get(DcMotorEx.class, MOTOR_LR),
                hardwareMap.get(DcMotorEx.class, MOTOR_RF),
                hardwareMap.get(DcMotorEx.class, MOTOR_RR));
        telemetry = FtcDashboard.getInstance().getTelemetry();

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(18.6256756258 * 4, DistanceUnit.MM);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();
        movement.setPinpoint(pinpoint);
    }

    @Override
    public void loop() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        long nowNs = System.nanoTime();
        double dt = prevNs == 0 ? 0 : (nowNs - prevNs) / 1e9;
        prevNs = nowNs;

        double rawFwd = stick(-gamepad1.left_stick_y) * spd;
        double rawRgt = stick( gamepad1.left_stick_x) * spd;
        double rot    = stick( gamepad1.right_stick_x) * spd;
        boolean rawManual = rawFwd != 0 || rawRgt != 0 || rot != 0;

        if (eX.pop(gamepad1.x) && slots[0] == null) slots[0] = snapshot();
        if (eDU.pop(gamepad1.dpad_up))              slots[0] = snapshot();
        if (eA.pop(gamepad1.a))                     slots[0] = null;
        if (eB.pop(gamepad1.b) && slots[1] == null) slots[1] = snapshot();
        if (eDD.pop(gamepad1.dpad_down))            slots[1] = snapshot();
        if (eY.pop(gamepad1.y))                     slots[1] = null;

        boolean has0 = slots[0] != null, has1 = slots[1] != null;
        int altIdx = (int)(getRuntime() / SWAP_PERIOD_SEC) & 1;

        Mode m = rawManual                                     ? Mode.MANUAL
                : gamepad1.x && has0                            ? Mode.HOLD_X
                  : gamepad1.b && has1                            ? Mode.HOLD_O
                    : ALTERNATE && has0 && has1 && !rampingActive() ? Mode.ALT
                      :                                                 Mode.MANUAL;

        // === DRIVER-CENTRIC ===
        // Драйвер стоит в (driverX, driverY) и смотрит на робота.
        // driverDir — направление "взгляда" в field-фрейме.
        // Стик драйвера живёт в кадре, повёрнутом на driverDir относительно робота:
        // "вперёд" у драйвера = направление на робота,
        // "вправо" = на 90° CW от этого направления.
        // Робот, двигаясь вбок, меняет driverDir => стик "вправо" крутит его по дуге вокруг драйвера.
        double rxIn = pose.getX(DistanceUnit.INCH);
        double ryIn = pose.getY(DistanceUnit.INCH);
        double ddx  = rxIn - driverX, ddy = ryIn - driverY;
        double driverDir = (ddx * ddx + ddy * ddy > 1.0)
                ? Math.atan2(ddy, ddx) : 0.0;

        double robotDir = pose.getHeading(AngleUnit.RADIANS);
        double[] moved  = rotateVector(rawRgt, rawFwd, driverDir - robotDir);
        double rgt = moved[0];
        double fwd = moved[1];

        double[] tgt = targetFor(m, altIdx);
        if (tgt == null) {
            applyRamp(fwd, rgt, rot, dt);          // цель = 0, если стики отпущены
            movement.driveVel(prevVel[0], prevVel[1], prevVel[2]);
        } else {
            resetRamp();
            movement.goToPoint(tgt[0], tgt[1], tgt[2]);
        }

        updateTelemetry(pose, m, altIdx, rawManual, driverDir);
        draw(pose);
    }

    private double[] targetFor(Mode m, int altIdx) {
        if (m == Mode.HOLD_X) return slots[0];
        if (m == Mode.HOLD_O) return slots[1];
        if (m == Mode.ALT)    return slots[altIdx];
        return null;
    }

    @Override
    public void stop() { movement.stop(); resetRamp(); }

    // =====================================================================

    private double[] snapshot() {
        Pose2D p = movement.getPose();
        return new double[]{
                p.getX(DistanceUnit.METER),
                p.getY(DistanceUnit.METER),
                p.getHeading(AngleUnit.RADIANS)
        };
    }

    private void updateTelemetry(Pose2D pose, Mode m, int altIdx, boolean rawManual, double driverDir) {
        String name;
        if      (m == Mode.HOLD_X) name = "→ X";
        else if (m == Mode.HOLD_O) name = "→ O";
        else if (m == Mode.ALT)    name = "ALT ↔ " + (altIdx == 0 ? "X" : "O");
        else                       name = rawManual     ? "manual"
                    : rampingActive() ? "ramp↓"
                      :                    "idle";

        telemetry.addData("mode", name);
        telemetry.addData("driver pos (in)", "%.1f, %.1f", driverX, driverY);
        telemetry.addData("driverDir", "%.1f°", Math.toDegrees(driverDir));
        telemetry.addData("X slot", fmtSlot(slots[0]));
        telemetry.addData("O slot", fmtSlot(slots[1]));
        telemetry.addData("pos (m)", "%6.2f, %6.2f, %5.1f°",
                pose.getX(DistanceUnit.METER),
                pose.getY(DistanceUnit.METER),
                pose.getHeading(AngleUnit.DEGREES));

        if (RAMP_ENABLE)
            telemetry.addData("ramp", "%.2f / %.2f / %.2f", prevVel[0], prevVel[1], prevVel[2]);

        double[] tgt = targetFor(m, altIdx);
        if (tgt != null) {
            telemetry.addData("dist / dyaw", "%.3f m / %.1f°",
                    movement.distanceTo(tgt[0], tgt[1]),
                    Math.toDegrees(Math.abs(normalizeAngle(
                            tgt[2] - pose.getHeading(AngleUnit.RADIANS)))));
            telemetry.addData("arrived", movement.atTarget(tgt[0], tgt[1], tgt[2]));
        }
        telemetry.update();
    }

    private static String fmtSlot(double[] p) {
        return p == null ? "(unset)"
                : String.format("%.2f, %.2f, %.0f°", p[0], p[1], Math.toDegrees(p[2]));
    }

    private void draw(Pose2D pose) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas c = packet.fieldOverlay();

        double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
        double half = 22.5 / CM_PER_INCH;
        double[] r = rotateVector(half, half, pose.getHeading(AngleUnit.RADIANS));

        // Робот
        c.setStroke("#4488FF");
        c.fillPolygon(
                new double[]{x + r[0], x - r[1], x - r[0], x + r[1]},
                new double[]{y + r[1], y + r[0], y - r[1], y - r[0]});

        // Драйвер: круг в его позиции + линия взгляда на робота
        c.setFill("#66FF00FF");   // полупрозрачный (если alpha не поддерживается — сплошной)
        c.fillCircle(driverX, driverY, driverRadius);
        c.setStroke("#FF00FF");
        c.strokeCircle(driverX, driverY, driverRadius);
        c.setStroke("#FFFF00");
        c.strokeLine(driverX, driverY, x, y);

        if (slots[0] != null) drawCircle(c, slots[0], "#00FF00");
        if (slots[1] != null) drawCircle(c, slots[1], "#FF8800");
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private static void drawCircle(Canvas c, double[] t, String color) {
        c.setStroke(color);
        c.setFill(color);
        double toInch = 100.0 / CM_PER_INCH;
        c.fillCircle(t[0] * toInch, t[1] * toInch, 2.0);
    }

    // =====================================================================
    // Ramping
    // =====================================================================

    private boolean rampingActive() {
        return RAMP_ENABLE
                && Math.abs(prevVel[0]) + Math.abs(prevVel[1]) + Math.abs(prevVel[2]) > 1e-3;
    }

    private void resetRamp() { prevVel[0] = prevVel[1] = prevVel[2] = 0; }

    private void applyRamp(double fwd, double rgt, double rot, double dt) {
        if (!RAMP_ENABLE) {
            prevVel[0] = fwd; prevVel[1] = rgt; prevVel[2] = rot;
            return;
        }
        if (dt <= 0) return;

        double maxT = rampStep(RAMP_TRANS_TIME, dt);
        double maxR = rampStep(RAMP_ROT_TIME,   dt);
        prevVel[0] += clamp(fwd - prevVel[0], maxT);
        prevVel[1] += clamp(rgt - prevVel[1], maxT);
        prevVel[2] += clamp(rot - prevVel[2], maxR);
    }

    private static double rampStep(double t, double dt) {
        return t <= 1e-6 ? Double.MAX_VALUE : dt / t;
    }

    private static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }

    // =====================================================================

    private static double stick(double v) {
        double a = Math.abs(v);
        return a < DEADZONE ? 0
                : Math.copySign(Math.pow((a - DEADZONE) / (1 - DEADZONE), expo), v);
    }

    private static double normalizeAngle(double a) {
        while (a >  Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static final class Edge {
        private boolean last;
        boolean pop(boolean now) { boolean r = now && !last; last = now; return r; }
    }
}