package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Movement;
import org.firstinspires.ftc.teamcode.Regulator;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.List;

@Config
@TeleOp(name = "Aim setting", group = "Test")
public final class AimSetting extends OpMode {
    Telemetry telemetry;
    Movement movement;
    Limelight3A limelight;
    Regulator forwardRegulator;
    Regulator strafeRegulator;
    Regulator rotRegulator;

    public static boolean fwdChange = false, strChange = false, rotChange = false;
    public static double fwdSecond = 1 / RobotConfig.targetTagHeightPx, strSecond = 0, rotSecond = 0;
    public static double period = 6;
    ElapsedTime elapsedTime = new ElapsedTime();


    @Override
    public void init() {
        movement = new Movement(
                hardwareMap.get(DcMotorEx.class, "motor_lf"),
                hardwareMap.get(DcMotorEx.class, "motor_lr"),
                hardwareMap.get(DcMotorEx.class, "motor_rf"),
                hardwareMap.get(DcMotorEx.class, "motor_rr"));
        telemetry = FtcDashboard.getInstance().getTelemetry();
        limelight = hardwareMap.get(Limelight3A.class, "LimeLight3A");
        limelight.pipelineSwitch(0);
        forwardRegulator = new Regulator();
        strafeRegulator = new Regulator();
        rotRegulator = new Regulator();
    }

    @Override
    public void loop() {
        forwardRegulator.coefficients.pid(RobotConfig.forwardP, RobotConfig.forwardI, RobotConfig.forwardD);
        strafeRegulator.coefficients.pid(RobotConfig.strafeP, RobotConfig.strafeI, RobotConfig.strafeD);
        rotRegulator.coefficients.pid(RobotConfig.aprilTagRotP, RobotConfig.aprilTagRotI, RobotConfig.aprilTagRotD);
        forwardRegulator.lpf.alpha = RobotConfig.forwardA;
        strafeRegulator.lpf.alpha = RobotConfig.strafeA;
        rotRegulator.lpf.alpha = RobotConfig.aprilTagRotA;
        // Считываем значения стиков с геймпада
        // Левый стик: Y — вперёд/назад, X — вправо/влево
        // Правый стик: X — поворот (по часовой стрелке — положительное значение)
        double forward  = -gamepad1.left_stick_y;  // инвертируем, так как вверх = -1
        double right    =  gamepad1.left_stick_x;
        double rotation =  gamepad1.right_stick_x;

        // Мёртвая зона для устранения дрейфа
        final double DEADZONE = 0.05;
        if (Math.abs(forward) < DEADZONE) forward = 0;
        if (Math.abs(right) < DEADZONE) right = 0;
        if (Math.abs(rotation) < DEADZONE) rotation = 0;

        // Ограничение максимальной скорости (например, 80%)
        double maxSpeed = 0.8;
        forward *= maxSpeed;
        right *= maxSpeed;
        rotation *= maxSpeed;

        if(gamepad1.x) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                double tx = result.getTx();
                List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();

                for (LLResultTypes.FiducialResult detection : detections) {
                    boolean second = elapsedTime.seconds() % period > period / 2.0;
                    boolean secondF = second && fwdChange;
                    boolean secondR = second && rotChange;
                    boolean secondS = second && strChange;

                    List <List <Double>> corners = detection.getTargetCorners();
                    for (int i = 0; i < corners.size(); i++) {
                        telemetry.addData(
                                "Corner " + i,
                                "(%.1f, %.1f)",
                                corners.get(i).get(0),
                                corners.get(i).get(1)
                        );
                    }
                    telemetry.addData("ID", detection.getFiducialId());

                    double leftSideHeight = corners.get(0).get(1) - corners.get(3).get(1);
                    double rightSideHeight = corners.get(1).get(1) - corners.get(2).get(1);
                    double tagHeightPx = (leftSideHeight + rightSideHeight) / 2.0;
                    double sidesRatio = (leftSideHeight - rightSideHeight) /
                            (leftSideHeight + rightSideHeight);
                    sidesRatio *= 100;
                    double forwardT = secondF ? fwdSecond : 1.0 / RobotConfig.targetTagHeightPx;
                    double forwardDist = 1.0 / tagHeightPx;
                    double rightT = strChange ? (second ? -strSecond : strSecond) : 0.0;
                    double rotT = rotChange ? (second ? -rotSecond : rotSecond) : 0.0;

                    telemetry.addData("E_FWD", forwardDist);
                    telemetry.addData("E_ROT", tx);
                    telemetry.addData("E_STRF", sidesRatio);

                    right = strafeRegulator.calculate(-sidesRatio+rightT, 0);
                    forward = forwardRegulator.calculate(-forwardDist+forwardT, 0);
                    rotation = rotRegulator.calculate(-tx+rotT, 0);

                    telemetry.addData("FWD_DER", forwardRegulator.lastDerivative);
                    telemetry.addData("FWD_FIL_DER", forwardRegulator.lastFilDerivative);
                }
            }
        }

        // Передаём скорости в движок Mecanum
        movement.driveVel(forward, right, rotation);

        // Выводим телеметрию
        telemetry.addData("Forward", forward);
        telemetry.addData("Right", right);
        telemetry.addData("Rotation", rotation);
        telemetry.update();
    }

    @Override
    public void stop() {
        movement.stop();
        limelight.stop();
    }

    @Override
    public void start() {
        limelight.start();
        elapsedTime.reset();
    }
}
