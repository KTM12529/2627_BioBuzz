//package org.firstinspires.ftc.teamcode.opmodes;
//
//import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_LF;
//import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_LR;
//import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_RF;
//import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_RR;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.canvas.Canvas;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
//import com.acmerobotics.dashboard.config.Config;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.Servo;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//import org.firstinspires.ftc.teamcode.Movement;
//import org.firstinspires.ftc.teamcode.TimeMovingAverage;
//
//@Config
//@TeleOp(name = "Odom test", group = "Test")
//public class OdomTest extends OpMode {
//    GoBildaPinpointDriver pinpoint;
//    private Movement movement;
//    public static double spd = 0.25;
//    public static double window = 0.5;
//    TimeMovingAverage filterX = new TimeMovingAverage(window);
//    TimeMovingAverage filterY = new TimeMovingAverage(window);
//    TimeMovingAverage filterM = new TimeMovingAverage(window);
//    @Override
//    public void init() {
//        movement = new Movement(
//                hardwareMap.get(DcMotorEx.class, MOTOR_LF),
//                hardwareMap.get(DcMotorEx.class, MOTOR_LR),
//                hardwareMap.get(DcMotorEx.class, MOTOR_RF),
//                hardwareMap.get(DcMotorEx.class, MOTOR_RR));
//        telemetry = FtcDashboard.getInstance().getTelemetry();
//        pinpoint = hardwareMap.get(
//                GoBildaPinpointDriver.class, "pinpoint"
//        );
//
//        pinpoint.setOffsets(
//                0, 0, DistanceUnit.MM
//        );
//
//        pinpoint.setEncoderResolution(
//                18.6256756258*4, // ticks per mm, пример для 8192 CPR и колеса 32 мм
//                DistanceUnit.MM
//        );
//
//        pinpoint.setEncoderDirections(
//                GoBildaPinpointDriver.EncoderDirection.REVERSED,
//                GoBildaPinpointDriver.EncoderDirection.REVERSED
//        );
//
//        pinpoint.resetPosAndIMU();
//    }
//
//    double[] rotateVector(double x, double y, double angle) {
//        return new double[] {x*Math.cos(angle) - y*Math.sin(angle),
//                x*Math.sin(angle) + y*Math.cos(angle)};
//    }
//
//    public void drawPos(Pose2D pos) {
//        FtcDashboard dashboard = FtcDashboard.getInstance();
//        TelemetryPacket packet = new TelemetryPacket();
//        Canvas c = packet.fieldOverlay();
//
//        double x = pos.getX(DistanceUnit.INCH);
//        double y = pos.getY(DistanceUnit.INCH);
//
//        c.strokeCircle(x, y, 9);
//
//        dashboard.sendTelemetryPacket(packet);
//    }
//
//    @Override
//    public void loop() {
//        filterX.setWindow(window);
//        filterY.setWindow(window);
//        filterM.setWindow(window);
//        // 30 to 150
//        pinpoint.update();
//        Pose2D pos = pinpoint.getPosition();
//        double[] localSpeed = rotateVector(pinpoint.getVelX(DistanceUnit.METER),
//                pinpoint.getVelY(DistanceUnit.METER),
//                -pinpoint.getHeading(AngleUnit.RADIANS));
//
//        drawPos(pos);
//
////        telemetry.addData("X", pos.getX(DistanceUnit.MM));
////        telemetry.addData("Y", pos.getY(DistanceUnit.MM));
////        telemetry.addData("Z", pos.getHeading(AngleUnit.DEGREES));
////        telemetry.addData("vx", localSpeed[0]);
////        telemetry.addData("vy", localSpeed[1]);
//
//        double vx = filterX.add(localSpeed[0]);
//        double vy = filterY.add(localSpeed[1]);
//        double vxm = filterM.add(movement.avgV());
//
//        telemetry.addData("vx", vx);
//        telemetry.addData("vy", vy);
//        telemetry.addData("vm", vxm);
//
//        double forward = Math.abs(gamepad1.left_stick_y) > 0.25
//                ? -Math.signum(gamepad1.left_stick_y)*spd : 0;
//
//        double right = Math.abs(gamepad1.left_stick_x) > 0.25
//                ? Math.signum(gamepad1.left_stick_x)*spd : 0;
//
//        double rotation = Math.abs(gamepad1.right_stick_x) > 0.25
//                ? Math.signum(gamepad1.right_stick_x)*spd : 0;
//
//        movement.drive(forward, right, rotation);
//    }
//
//    @Override
//    public void stop() {
//    }
//}
