
package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.driverDir;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.teleOpSpeed;
import static org.firstinspires.ftc.teamcode.misc.Util.applyControlFrame;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.misc.RobotConfig;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;
import org.firstinspires.ftc.teamcode.modules.Robot;

@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(
        name = "Full TeleOp22",
        group = "TeleOp"
)
public class Tele_Op_test extends OpMode {

    // ===== НАСТРОЙКИ HEADING HOLD =====

    public static double TARGET_HEADING = 45.0;
    public static double HEADING_P = 4.0;
    public static double HEADING_TOLERANCE = 2.0;

    private GoBildaPinpointDriver pinpoint;
    private Robot robot;

    private final VelocityRamp ramp = new VelocityRamp();

    // ===== СОСТОЯНИЯ TELEOP =====

    private boolean shooterOn = false;
    private boolean intakeOn = false;
    private boolean shootingReady = false;

    private boolean prevRT;

    // ===== AUTO OVERRIDE X =====

    private enum AutoOverride {
        DRIVING,
        SPINNING,
        SHOOTING
    }

    private AutoOverride autoOverride = null;

    // ===== НОРМАЛИЗАЦИЯ УГЛА =====

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }

        return angle;
    }

    @Override
    public void init() {

        robot = new Robot(hardwareMap);

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        telemetry = FtcDashboard.getInstance().getTelemetry();
    }

    @Override
    public void start() {
        ramp.reset();
    }

    @Override
    public void loop() {

        // ===== X: АВТОНОМНЫЙ ОВЕРРАЙД =====

        if (gamepad1.x) {
            runAutoShootOverride();
            telemetry.update();
            return;
        }

        if (autoOverride != null) {

            robot.shooter.stop();

            shooterOn = false;

            ramp.reset();

            autoOverride = null;
        }

        // ===== PINPOINT =====

        robot.movement.updatePinpoint();

        Pose2D pose = robot.movement.getPose();

        // ===== ДВИЖЕНИЕ =====

        double rawFwd =
                stick(-gamepad1.left_stick_y) * teleOpSpeed;

        double rawRgt =
                stick(gamepad1.left_stick_x) * teleOpSpeed;

        double rot;

        if (gamepad1.right_bumper) {

            double currentHeading =
                    pose.getHeading(AngleUnit.RADIANS);

            double targetHeading =
                    Math.toRadians(TARGET_HEADING);

            double error = normalizeAngle(
                    targetHeading - currentHeading
            );

            if (Math.abs(error) <
                    Math.toRadians(HEADING_TOLERANCE)) {

                rot = 0;

            } else {

                rot = -HEADING_P * error / 6.0;

                rot = Math.max(
                        -1.0,
                        Math.min(1.0, rot)
                );
            }

        } else {

            rot = stick(gamepad1.right_stick_x)
                    * teleOpSpeed;
        }

        double robotDir =
                pose.getHeading(AngleUnit.RADIANS);

        double[] moved = applyControlFrame(
                rawRgt,
                rawFwd,
                driverDir - robotDir
        );

        double[] v = ramp.update(
                moved[1],
                moved[0],
                rot
        );

        robot.movement.driveVel(
                v[0],
                v[1],
                v[2]
        );

        // ===== ЧТЕНИЕ КНОПОК =====

        boolean lbHeld = gamepad1.left_bumper;

        boolean ltHeld =
                gamepad1.left_trigger > 0.5;

        boolean rtPressed =
                gamepad1.right_trigger > 0.5;

        // ===== INTAKE RT =====

        if (!lbHeld && !ltHeld &&
                rtPressed && !prevRT) {

            intakeOn = !intakeOn;
        }

        prevRT = rtPressed;

        // ===== SHOOTER =====

        if (ltHeld) {

            if (shooterOn) {
                robot.shooter.stop();
                shooterOn = false;
            }

            shootingReady = false;

        } else {

            if (lbHeld && !shooterOn) {

                robot.shooter.start(
                        RobotConfig.shooterPowerFast
                );

                shooterOn = true;
                shootingReady = false;

            } else if (!lbHeld && shooterOn) {

                robot.shooter.stop();

                shooterOn = false;
                shootingReady = false;
            }
        }

        if (shooterOn) {
            robot.shooter.update();
        }

        boolean ready =
                shooterOn && robot.shooter.reachedSpeed();

        if (ready) {
            shootingReady = true;
        }

        // ===== INTAKE =====

        if (ltHeld) {

            robot.intakeReverse();

        } else if (lbHeld || intakeOn) {

            robot.intakeOn();

        } else {

            robot.intakeOff();
        }

        // ===== SORTING + LOCKER =====

        if (ltHeld) {

            robot.sortingReverse();
            robot.unlock();

        } else if (lbHeld && shootingReady) {

            robot.sortingOn();
            robot.unlock();

        } else {

            robot.sortingOff();
            robot.lock();
        }

        // ===== ТЕЛЕМЕТРИЯ =====

        telemetry.addData(
                "Target heading",
                TARGET_HEADING
        );

        telemetry.addData(
                "Current heading",
                pose.getHeading(AngleUnit.DEGREES)
        );

        telemetry.addData(
                "Heading Hold",
                gamepad1.right_bumper
        );

        telemetry.addData(
                "Shooter",
                shooterOn ? "ON" : "OFF"
        );

        telemetry.addData("Ready", ready);

        telemetry.addData(
                "Locker",
                (ltHeld || (lbHeld && ready))
                        ? "UNLOCK"
                        : "LOCK"
        );

        telemetry.addData(
                "Intake",
                intakeOn ? "ON" : "OFF"
        );

        if (shooterOn) {

            telemetry.addData(
                    "velocity",
                    robot.shooter.getVelocity()
            );

            telemetry.addData(
                    "targetVel",
                    robot.shooter.getTargetVelocity()
            );

            telemetry.addData(
                    "thresholdVel",
                    robot.shooter.getThresholdVelocity()
            );
        }

        telemetry.update();
    }

    // ===== X: AUTO SHOOT OVERRIDE =====

    private void runAutoShootOverride() {

        if (autoOverride == null) {

            autoOverride = AutoOverride.DRIVING;

            robot.shooter.stop();

            shooterOn = false;

            ramp.reset();
        }

        prevRT =
                gamepad1.right_trigger > 0.5;

        robot.movement.updatePinpoint();

        final double TX = AutoShootPark.SHOOT_X;
        final double TY = AutoShootPark.SHOOT_Y;
        final double TYAW = AutoShootPark.SHOOT_YAW;

        switch (autoOverride) {

            case DRIVING: {

                if (robot.movement.goToPoint(
                        TX, TY, TYAW
                )) {

                    robot.shooter.start(
                            RobotConfig.shooterPowerSlow
                    );

                    autoOverride = AutoOverride.SPINNING;
                }

                break;
            }

            case SPINNING: {

                robot.movement.goToPoint(
                        TX, TY, TYAW
                );

                robot.shooter.update();

                if (robot.shooter.reachedSpeed()) {

                    robot.intakeOn();
                    robot.sortingOn();
                    robot.unlock();

                    autoOverride = AutoOverride.SHOOTING;
                }

                break;
            }

            case SHOOTING: {

                robot.movement.goToPoint(
                        TX, TY, TYAW
                );

                robot.shooter.update();

                if (robot.shooter.reachedSpeed()) {

                    robot.intakeOn();
                    robot.sortingOn();
                    robot.unlock();

                } else {

                    robot.intakeOff();
                    robot.sortingOff();
                    robot.lock();
                }

                break;
            }
        }

        telemetry.addLine(
                "AUTO OVERRIDE"
        );

        telemetry.addData(
                "State",
                autoOverride
        );

        telemetry.addData(
                "Pose",
                robot.movement.getPose()
        );

        telemetry.addData(
                "Shooter velocity",
                robot.shooter.getVelocity()
        );
    }

    @Override
    public void stop() {

        ramp.reset();

        robot.stopAll();

        robot.lock();
    }
}
