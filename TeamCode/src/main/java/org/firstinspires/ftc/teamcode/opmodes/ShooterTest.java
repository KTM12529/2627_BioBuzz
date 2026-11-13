package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.modules.Robot;

@TeleOp(name = "ShooterTest", group = "Test")
public class ShooterTest extends LinearOpMode {

    private Robot robot;

    // два независимых таймера: ramp триггеров и дебаунс кнопок
    private final ElapsedTime rampTimer   = new ElapsedTime();
    private final ElapsedTime toggleTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        // intake вниз + запуск втягивания, сортировка включена
        robot.intakeDown();
        robot.intakeOn();
        robot.sortingOn();

        telemetry = FtcDashboard.getInstance().getTelemetry();
        telemetry.addLine("LB (удерж.) — unlock L,   RB (удерж.) — unlock R");
        telemetry.addLine("RT/LT — ramp power,  X — сброс,  B — toggle I");
        telemetry.update();

        waitForStart();
        rampTimer.reset();
        toggleTimer.reset();

        double targetPower = 0;

        try {
            while (opModeIsActive()) {
                // ---- LB / RB: удержание = unlock, отпускание = lock ----
                if (gamepad1.left_bumper)  robot.unlockL(); else robot.lockL();
                if (gamepad1.right_bumper) robot.unlockR(); else robot.lockR();

                // ---- накопление мощности по триггерам (шаг ~5 Гц) ----
                if (gamepad1.x) {
                    targetPower = 0;
                } else if (rampTimer.milliseconds() > 200) {
                    targetPower += gamepad1.right_trigger / 50.0;
                    targetPower -= gamepad1.left_trigger  / 50.0;
                    targetPower = Range.clip(targetPower, 0, 1);
                    rampTimer.reset();
                }

                // ---- тоггл интеграла (дебаунс отдельным таймером) ----
                if (gamepad1.b && toggleTimer.milliseconds() > 250) {
                    robot.shooter.setIntegralEnabled(!robot.shooter.integralIsEnabled());
                    toggleTimer.reset();
                }

                // ---- в контур скорости ----
                robot.shooter.setTargetPower(targetPower);
                robot.shooter.update();

                telemetry.addData("target power",    "%.2f", targetPower);
                telemetry.addData("target velocity", "%.0f", robot.shooter.getTargetVelocity());
                telemetry.addData("velocity",        "%.0f", robot.shooter.getVelocity());
                telemetry.addData("at target",       robot.shooter.atTarget());
                telemetry.addData("integral",        robot.shooter.integralIsEnabled());
                telemetry.addData("L locker",        gamepad1.left_bumper  ? "UNLOCK" : "lock");
                telemetry.addData("R locker",        gamepad1.right_bumper ? "UNLOCK" : "lock");
                telemetry.update();
            }
        } finally {
            // безопасный выход из опмода
            robot.intakeOff();
            robot.sortingOff();
            robot.shooter.stop();
            robot.lock();
        }
    }
}