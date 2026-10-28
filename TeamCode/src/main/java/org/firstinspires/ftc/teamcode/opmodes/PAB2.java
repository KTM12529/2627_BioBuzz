package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConfig.HAND_CLOSED;
import static org.firstinspires.ftc.teamcode.RobotConfig.HAND_OPEN;
import static org.firstinspires.ftc.teamcode.RobotConfig.HAND_PERIOD;
import static org.firstinspires.ftc.teamcode.RobotConfig.HAND_THRESH;
import static org.firstinspires.ftc.teamcode.RobotConfig.K_MAX_SPEED;
import static org.firstinspires.ftc.teamcode.RobotConfig.LIMELIGHT_NAME;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_LF;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_LR;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_RF;
import static org.firstinspires.ftc.teamcode.RobotConfig.MOTOR_RR;
import static org.firstinspires.ftc.teamcode.RobotConfig.POLLEN_PIPELINE;
import static org.firstinspires.ftc.teamcode.RobotConfig.POWER_DEADZONE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.Movement;
import org.firstinspires.ftc.teamcode.Regulator;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.List;

@TeleOp(name = "Pollen aim bot 2", group = "Test")
public final class PAB2 extends OpMode {



    private Movement movement;
    private Limelight3A limelight;
    private final Regulator forwardRegulator = new Regulator();
    private final Regulator rotRegulator = new Regulator();
    private ElapsedTime timer;
    Servo hand;

    @Override
    public void init() {
        movement = new Movement(
                hardwareMap.get(DcMotorEx.class, MOTOR_LF),
                hardwareMap.get(DcMotorEx.class, MOTOR_LR),
                hardwareMap.get(DcMotorEx.class, MOTOR_RF),
                hardwareMap.get(DcMotorEx.class, MOTOR_RR));

        telemetry = FtcDashboard.getInstance().getTelemetry();

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(POLLEN_PIPELINE);

        forwardRegulator.coefficients.pid(
                RobotConfig.forwardP, RobotConfig.forwardI, RobotConfig.forwardD);
        rotRegulator.coefficients.pid(
                RobotConfig.pollenRotP, RobotConfig.pollenRotI, RobotConfig.pollenRotD);

        hand = hardwareMap.get(Servo.class, "hand");

        timer = new ElapsedTime();
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        forwardRegulator.coefficients.pid(
                RobotConfig.forwardP, RobotConfig.forwardI, RobotConfig.forwardD);
        rotRegulator.coefficients.pid(
                RobotConfig.pollenRotP, RobotConfig.pollenRotI, RobotConfig.pollenRotD);

        double forward  = applyDeadzone(-gamepad1.left_stick_y);
        double right    = applyDeadzone( gamepad1.left_stick_x);
        double rotation = applyDeadzone( gamepad1.right_stick_x);

        forward  *= K_MAX_SPEED;
        right    *= K_MAX_SPEED;
        rotation *= K_MAX_SPEED;

        if (gamepad1.x) {
            double[] rf = aimAtPollen(rotation, forward);
            rotation = rf[0];
            forward = rf[1];
        }

        movement.driveVel(forward, right, rotation);

        telemetry.addData("Forward", forward);
        telemetry.addData("Right", right);
        telemetry.addData("Rotation", rotation);
        telemetry.update();
    }

    /**
     * Корректирует поворот робота по данным Limelight.
     * Возвращает исходное значение rotation, если цели не найдены.
     */
    private double[] aimAtPollen(double fallbackRotation, double fallbackFwd) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return new double[]{fallbackRotation, fallbackFwd};
        }

        List<LLResultTypes.ColorResult> colorResults = result.getColorResults();
        if (colorResults.isEmpty()) {
            return new double[]{fallbackRotation, fallbackFwd};
        }

        // Используем первую найденную цель
        LLResultTypes.ColorResult target = colorResults.get(0);
        double txDegrees = target.getTargetXDegrees();
        double area = target.getTargetArea();
        double distance = area > 0 ? (1.0 / Math.sqrt(area)) : 0.0;

        telemetry.addData("DIST", distance);
        telemetry.addData("X_DEG", txDegrees);

        if(distance < HAND_THRESH) {
            double t = timer.seconds() % (HAND_PERIOD * 2);
            if(t > HAND_PERIOD) {
                openHand();
            } else {
                closeHand();
            }
        } else {
            closeHand();
        }

        return new double[]{
                rotRegulator.calculate(-txDegrees, 0),
                RobotConfig.pollenV};
    }

    public void openHand() {
        hand.setPosition(HAND_OPEN/(360.0 * 5.0));
    }

    public void closeHand() {
        hand.setPosition(HAND_CLOSED/(360.0 * 5.0));
    }

    private static double applyDeadzone(double value) {
        return Math.abs(value) < POWER_DEADZONE ? 0.0 : value;
    }

    @Override
    public void stop() {
        movement.stop();
        limelight.stop();
    }

    private double getBatteryVoltage() {
        double batteryVoltage = -1.0;

        if (hardwareMap != null) {
            for (LynxModule m : hardwareMap.getAll(LynxModule.class)) {
                batteryVoltage =
                        Math.max(batteryVoltage, m.getInputVoltage(VoltageUnit.VOLTS));
            }
        }

        return batteryVoltage;
    }
}