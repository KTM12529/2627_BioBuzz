package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConfig.CM_PER_INCH;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_LF;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_LR;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_RF;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_RR;
import static org.firstinspires.ftc.teamcode.RobotConfig.expo;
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
@TeleOp(name = "AutoTrial: hold-to-go", group = "Test")
public class AT2 extends OpMode {

    public static double DEADZONE = 0.05;
    public static double spd      = 0.7;

    /** Чередовать X ↔ O, когда обе точки заданы. */
    public static boolean ALTERNATE       = false;
    public static double  SWAP_PERIOD_SEC = 4.0;

    private GoBildaPinpointDriver pinpoint;
    private Movement movement;

    /** [0] = X, [1] = O; null = не задана. {x, y, yawCCW} в метрах/радианах. */
    private final double[][] slots = new double[2][];

    private int    altIndex = 0;
    private double altT     = 0;

    // edge-детекторы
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

        // ---- 1. Ввод стиков ----
        double fwd = stick(-gamepad1.left_stick_y) * spd;
        double rgt = stick( gamepad1.left_stick_x) * spd;
        double rot = stick( gamepad1.right_stick_x) * spd;
        boolean manual = fwd != 0 || rgt != 0 || rot != 0;

        // ---- 2. Сохранение/сброс точек ----
        // Первое нажатие X/B при пустом слоте = сохранение текущей позы.
        if (eX.pop(gamepad1.x) && slots[0] == null) slots[0] = snapshot();
        if (eB.pop(gamepad1.b) && slots[1] == null) slots[1] = snapshot();
        // Dpad-up/down — перезапись явно.
        if (eDU.pop(gamepad1.dpad_up))   slots[0] = snapshot();
        if (eDD.pop(gamepad1.dpad_down)) slots[1] = snapshot();
        // A / Y — сброс слота.
        if (eA.pop(gamepad1.a)) slots[0] = null;
        if (eY.pop(gamepad1.y)) slots[1] = null;

        // ---- 3. Выбор режима (одна ветка) ----
        boolean holdX = gamepad1.x && slots[0] != null;
        boolean holdO = gamepad1.b && slots[1] != null;
        boolean altOn = ALTERNATE && slots[0] != null && slots[1] != null
                && !manual && !holdX && !holdO;

        if (manual) {
            movement.driveVel(fwd, rgt, rot);
        } else if (holdX) {
            movement.goToPoint(slots[0][0], slots[0][1], slots[0][2]);
        } else if (holdO) {
            movement.goToPoint(slots[1][0], slots[1][1], slots[1][2]);
        } else if (altOn) {
            if (getRuntime() - altT >= SWAP_PERIOD_SEC) {
                altT = getRuntime();
                altIndex ^= 1;
            }
            double[] t = slots[altIndex];
            movement.goToPoint(t[0], t[1], t[2]);
        } else {
            movement.driveVel(0, 0, 0);
            altT = getRuntime();   // свежий таймер к моменту входа в alternate
        }

        // ---- 4. Телеметрия + field overlay ----
        Pose2D pose = pinpoint.getPosition();
        updateTelemetry(pose, manual, holdX, holdO, altOn);
        draw(pose);
    }

    @Override
    public void stop() { movement.stop(); }

    // =====================================================================
    private double[] snapshot() {
        Pose2D p = movement.getPose();
        return new double[]{
                p.getX(DistanceUnit.METER),
                p.getY(DistanceUnit.METER),
                p.getHeading(AngleUnit.RADIANS)
        };
    }

    private void updateTelemetry(Pose2D pose,
                                 boolean manual, boolean holdX, boolean holdO, boolean altOn) {
        String mode = manual ? "manual"
                : holdX  ? "→ X"
                  : holdO  ? "→ O"
                    : altOn  ? ("ALT ↔ " + (altIndex == 0 ? "X" : "O"))
                      : "idle";

        telemetry.addData("mode", mode);
        telemetry.addData("X slot", fmtSlot(slots[0]));
        telemetry.addData("O slot", fmtSlot(slots[1]));
        telemetry.addData("pos (m)", "%6.2f, %6.2f, %5.1f°",
                pose.getX(DistanceUnit.METER),
                pose.getY(DistanceUnit.METER),
                pose.getHeading(AngleUnit.DEGREES));

        double[] tgt = holdX ? slots[0]
                : holdO ? slots[1]
                  : altOn ? slots[altIndex]
                    : null;
        if (tgt != null) {
            telemetry.addData("dist / dyaw",
                    "%.3f m / %.1f°",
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

        double x = pose.getX(DistanceUnit.INCH);
        double y = pose.getY(DistanceUnit.INCH);
        double w = 45.0 / CM_PER_INCH, h = 45.0 / CM_PER_INCH;
        double[] r = rotateVector(w / 2, h / 2, pose.getHeading(AngleUnit.RADIANS));

        c.setStroke("#4488FF");
        c.fillPolygon(
                new double[]{x + r[0], x - r[1], x - r[0], x + r[1]},
                new double[]{y + r[1], y + r[0], y - r[1], y - r[0]});

        if (slots[0] != null) drawCircle(c, slots[0], "#00FF00");
        if (slots[1] != null) drawCircle(c, slots[1], "#FF8800");

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private static void drawCircle(Canvas c, double[] t, String color) {
        c.setStroke(color);
        c.setFill(color);
        // метры → дюймы для fieldOverlay
        double xi = t[0] * 100.0 / CM_PER_INCH;
        double yi = t[1] * 100.0 / CM_PER_INCH;
        c.fillCircle(xi, yi, 2.0);
    }

    // =====================================================================
    private static double stick(double v) {
        double a = Math.abs(v);
        if (a < DEADZONE) return 0.0;
        double n = (a - DEADZONE) / (1.0 - DEADZONE);
        return Math.copySign(Math.pow(n, expo), v);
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