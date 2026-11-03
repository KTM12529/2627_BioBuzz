package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.misc.RobotConfig.driverDir;
import static org.firstinspires.ftc.teamcode.misc.RobotConfig.teleOpSpeed;
import static org.firstinspires.ftc.teamcode.misc.Util.applyControlFrame;
import static org.firstinspires.ftc.teamcode.misc.Util.stick;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.modules.Movement;
import org.firstinspires.ftc.teamcode.misc.VelocityRamp;

/**
 * Обычный TeleOp: левый стик — движение, правый — поворот.
 */
@Config
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "TeleOp")
public class TeleOp extends OpMode {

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

        // field-centric → поворот на (driverDir - robotDir);
        // robot-centric → вектор без изменений.
        double robotDir = pose.getHeading(AngleUnit.RADIANS);
        double[] moved  = applyControlFrame(rawRgt, rawFwd, driverDir - robotDir);

        double[] v = ramp.update(moved[1], moved[0], rot);
        movement.driveVel(v[0], v[1], v[2]);
    }

    @Override
    public void stop() {
        ramp.reset();
        movement.stop();
    }
}
