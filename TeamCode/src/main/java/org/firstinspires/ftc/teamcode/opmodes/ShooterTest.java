package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.modules.Robot;
import org.firstinspires.ftc.teamcode.modules.Shooter;

@Config
@TeleOp(name = "ShooterTest", group = "Test")
public class ShooterTest extends LinearOpMode {

    /** Целевая мощность (доля от Shooter.MAX_VELOCITY, 0..1). Меняется из Dashboard. */
    public static double targetPower = 0.85;

    private Robot robot;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        telemetry = FtcDashboard.getInstance().getTelemetry();
        telemetry.addLine("Config: ShooterTest.targetPower, Shooter.kP/MAX_VELOCITY/velocityTol");
        telemetry.addLine("A — запуск, B — стоп");
        telemetry.addLine("Пока пушка не раскручена — intake/sorting off, локи защёлкнуты.");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                if (robot.shooter.isRunning()) {
                    robot.shooter.setTargetPower(targetPower);
                }

                if (gamepad1.a && !robot.shooter.isRunning()) {
                    robot.shooter.start(targetPower);
                }
                if (gamepad1.b) {
                    robot.shooter.stop();
                }

                robot.shooter.update();

                // автоматика intake/sorting/lock от раскрутки
                if (!robot.shooter.reachedSpeed()) {
                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                } else {
                    robot.intakeOn();
                    robot.sortingOnSlow();
                    robot.unlock();
                }

                double target    = robot.shooter.getTargetVelocity();
                double velocity  = robot.shooter.getVelocity();
                double threshold = robot.shooter.getThresholdVelocity();

                telemetry.addData("running",      robot.shooter.isRunning());
                telemetry.addData("reached",      robot.shooter.reachedSpeed());
                telemetry.addData("velocity",     velocity);
                telemetry.addData("targetVel",    target);
                telemetry.addData("thresholdVel", threshold);
                telemetry.addData("targetPower",  targetPower);
                telemetry.addData("kP",           Shooter.kP);
                telemetry.addData("MAX_VELOCITY", Shooter.MAX_VELOCITY);
                telemetry.addData("velocityTol",  Shooter.velocityTol);
                telemetry.update();
            }
        } finally {
            robot.intakeOff();
            robot.sortingOff();
            robot.shooter.stop();
            robot.lock();
        }
    }
}