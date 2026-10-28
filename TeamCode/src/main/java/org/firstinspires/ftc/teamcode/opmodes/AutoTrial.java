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
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Movement;
import org.firstinspires.ftc.teamcode.TimeMovingAverage;

@Config
@TeleOp(name = "Odometer teleop", group = "Test")
public class AutoTrial extends OpMode {
    public static double DEADZONE = 0.0;

    /** Масштаб входа: стик = ±1 → driveVel получает ±spd (а дальше P/V/S). */
    public static double spd    = 0.7;
    public static double window = 0.5;

    private GoBildaPinpointDriver pinpoint;
    private Movement movement;

    private final TimeMovingAverage filterX   = new TimeMovingAverage(window);
    private final TimeMovingAverage filterY   = new TimeMovingAverage(window);
    private final TimeMovingAverage filterRot = new TimeMovingAverage(window);

    @Override
    public void init() {
        movement = new Movement(
                hardwareMap.get(DcMotorEx.class, MOTOR_LF),
                hardwareMap.get(DcMotorEx.class, MOTOR_LR),
                hardwareMap.get(DcMotorEx.class, MOTOR_RF),
                hardwareMap.get(DcMotorEx.class, MOTOR_RR));

        telemetry = FtcDashboard.getInstance().getTelemetry();

        movement.telemetry = telemetry;

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(18.6256756258 * 4, DistanceUnit.MM);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();

        // связываем Pinpoint с Movement для driveVel()
        movement.setPinpoint(pinpoint);
    }

    @Override
    public void loop() {
        // Вход: ±1 со стика (с дедзоной) → *spd → в регулятор.
        double forward  = stick(-gamepad1.left_stick_y) * spd;
        double right    = stick( gamepad1.left_stick_x) * spd;
        double rotation = stick( gamepad1.right_stick_x) * spd;

        // Здесь же внутри вызывается pinpoint.update().
        movement.driveVel(forward, right, rotation);

        // Свежие данные (после update() внутри driveVel).
        Pose2D pos = pinpoint.getPosition();
        double[] local = rotateVector(
                pinpoint.getVelX(DistanceUnit.METER),
                pinpoint.getVelY(DistanceUnit.METER),
                -pinpoint.getHeading(AngleUnit.RADIANS));
        double curRot = -pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        filterX.setWindow(window);
        filterY.setWindow(window);
        filterRot.setWindow(window);
        double vx = filterX.add(local[0]);
        double vy = filterY.add(-local[1]);
        double vr = filterRot.add(curRot);

        drawPos(pos);

        // Телеметрия: цели в физических единицах + фактические + отфильтрованные.
        telemetry.addData("target fwd ", forward  * Movement.MAX_FWD_VEL);
        telemetry.addData("target side", right    * Movement.MAX_SIDE_VEL);
        telemetry.addData("target rot ", rotation * Movement.MAX_ROT_VEL);

        telemetry.addData("cur fwd  raw/filt", "%7.3f / %7.3f", local[0], vx);
        telemetry.addData("cur side raw/filt", "%7.3f / %7.3f", -local[1], vy);
        telemetry.addData("cur rot  raw/filt", "%7.3f / %7.3f", curRot,   vr);

        telemetry.addData("pos (in)",
                "%7.2f, %7.2f, %6.1f deg",
                pos.getX(DistanceUnit.INCH),
                pos.getY(DistanceUnit.INCH),
                pos.getHeading(AngleUnit.DEGREES));

        telemetry.update();
        pinpoint.update();
    }

    @Override
    public void stop() {
        movement.stop();
    }

    private static double stick(double v) {
        double a = Math.abs(v);
        if (a < DEADZONE) return 0.0;
        double norm = (a - DEADZONE) / (1.0 - DEADZONE);
        return Math.copySign(Math.pow(norm, expo), v);   // expo = 1.5..2.0
    }

    private void drawPos(Pose2D pos) {
        TelemetryPacket packet = new TelemetryPacket();
        Canvas c = packet.fieldOverlay();

        double x = pos.getX(DistanceUnit.INCH);
        double y = pos.getY(DistanceUnit.INCH);
        double w = 45.0 / CM_PER_INCH;
        double h = 45.0 / CM_PER_INCH;
        double[] robot = rotateVector(w / 2, h / 2, pos.getHeading(AngleUnit.RADIANS));

        c.fillPolygon(
                new double[]{x + robot[0], x - robot[1], x - robot[0], x + robot[1]},
                new double[]{y + robot[1], y + robot[0], y - robot[1], y - robot[0]});

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}