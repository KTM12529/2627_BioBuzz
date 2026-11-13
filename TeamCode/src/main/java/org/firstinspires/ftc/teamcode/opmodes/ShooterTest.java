package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.modules.Robot;

@TeleOp(name = "ShooterTest", group = "Test")
public class ShooterTest extends LinearOpMode {

    private Robot robot;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        // intake вниз + запуск втягивания, сортировка включена
        robot.intakeDown();
        robot.intakeOn();
        robot.sortingOn();

        telemetry = FtcDashboard.getInstance().getTelemetry();
        telemetry.addLine("LB (удерж.) — unlock L,   RB (удерж.) — unlock R");
        telemetry.addLine("A — start shooter,  B — stop shooter");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                // ---- LB / RB: удержание = unlock, отпускание = lock ----
                if (gamepad1.left_bumper)  robot.unlockL(); else robot.lockL();
                if (gamepad1.right_bumper) robot.unlockR(); else robot.lockR();

                // ---- управление пушкой ----
                if (gamepad1.a) robot.shooter.start();
                if (gamepad1.b) robot.shooter.stop();

                robot.shooter.update();

                telemetry.addData("running",  robot.shooter.isRunning());
                telemetry.addData("target",   "%.0f", robot.shooter.getTargetVelocity());
                telemetry.addData("velocity", "%.0f", robot.shooter.getVelocity());
                telemetry.addData("reached",  robot.shooter.reachedSpeed());
                telemetry.addData("L locker", gamepad1.left_bumper  ? "UNLOCK" : "lock");
                telemetry.addData("R locker", gamepad1.right_bumper ? "UNLOCK" : "lock");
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
