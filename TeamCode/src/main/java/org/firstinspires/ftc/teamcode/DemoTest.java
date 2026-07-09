package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;


@TeleOp(name = "DemoTest", group = "Test")
public class DemoTest extends OpMode {
    Limelight3A limelight;
//    Telemetry telemetry;
    IMU imu;


    @Override
    public void init() {
        telemetry = FtcDashboard.getInstance().getTelemetry();
        limelight = hardwareMap.get(Limelight3A.class, "LimeLight3A");
        imu = hardwareMap.get(IMU.class, "imu");
        limelight.pipelineSwitch(0);
    }

    @Override
    public void start() {
        limelight.start();
        imu.resetYaw();
        FtcDashboard.getInstance().clearTelemetry();
    }

    @Override
    public void stop() {
        limelight.stop();
    }

    @Override
    public void loop() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double yaw = orientation.getYaw(AngleUnit.DEGREES)+180;
        if(yaw>180) limelight.updateRobotOrientation(yaw-360);
        else limelight.updateRobotOrientation(yaw);
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double tx = result.getTx(); // Горизонтальный угол (влево/вправо)
            double ty = result.getTy(); // Вертикальный угол (вверх/вниз)

            telemetry.addData("tx (горизонт. угол)", tx);
            telemetry.addData("ty (вертик. угол)", ty);

            Pose3D pose = result.getBotpose();
            Position position = pose.getPosition();
            YawPitchRollAngles angles = pose.getOrientation();
            telemetry.addData("x", position.x);
            telemetry.addData("y", position.y);
            telemetry.addData("z", position.z);
            telemetry.addData("roll", angles.getRoll());
            telemetry.addData("pitch", angles.getPitch());
            telemetry.addData("yaw", angles.getYaw());
        }

        telemetry.update();
    }
}
