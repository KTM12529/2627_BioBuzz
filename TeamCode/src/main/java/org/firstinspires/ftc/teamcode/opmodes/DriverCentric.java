package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.CM_PER_INCH;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.teleOpSpeed;
import static org.firstinspires.ftc.teamcode.misc.Util.rotateVector;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.modules.Movement;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;


// Реализация бесполезной, но прикольной идеи
@Disabled
@Config
@TeleOp(name = "Driver-centric TeleOp", group = "TeleOp")
public class DriverCentric extends OpMode {

    /** Позиция драйвера на поле, дюймы (та же система координат, что и поле). */
    public static double driverX = 0.0;
    public static double driverY = 0.0;
    /** Радиус круга драйвера при отрисовке, дюймы. */
    public static double driverRadius = 6.0;

    private GoBildaPinpointDriver pinpoint;
    private Movement movement;
    private final VelocityRamp ramp = new VelocityRamp();

    @Override
    public void init() {
        movement = new Movement(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        movement.setPinpoint(pinpoint);
    }

    @Override
    public void loop() {
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        double rawFwd = stick(-gamepad1.left_stick_y) * teleOpSpeed;
        double rawRgt = stick( gamepad1.left_stick_x) * teleOpSpeed;
        double rot    = stick( gamepad1.right_stick_x) * teleOpSpeed;

        // === DRIVER-CENTRIC ===
        // Драйвер стоит в (driverX, driverY) и смотрит на робота.
        // «Вперёд» у драйвера = направление на робота,
        // «вправо» = на 90° CW от этого направления.
        double rxIn = pose.getX(DistanceUnit.INCH);
        double ryIn = pose.getY(DistanceUnit.INCH);
        double ddx  = rxIn - driverX, ddy = ryIn - driverY;
        double driverDir = (ddx * ddx + ddy * ddy > 1.0)
                ? Math.atan2(ddy, ddx) : 0.0;

        double robotDir = pose.getHeading(AngleUnit.RADIANS);
        double[] moved  = rotateVector(rawRgt, rawFwd, driverDir - robotDir);

        double[] v = ramp.update(moved[1], moved[0], rot);
        movement.driveVel(v[0], v[1], v[2]);

        draw(pose);
    }

    @Override
    public void stop() {
        ramp.reset();
        movement.stop();
    }

    // =====================================================================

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
        c.setFill("#66FF00FF");
        c.fillCircle(driverX, driverY, driverRadius);
        c.setStroke("#FF00FF");
        c.strokeCircle(driverX, driverY, driverRadius);
        c.setStroke("#FFFF00");
        c.strokeLine(driverX, driverY, x, y);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}
