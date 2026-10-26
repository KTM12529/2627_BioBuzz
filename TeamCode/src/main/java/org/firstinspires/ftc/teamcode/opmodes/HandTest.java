package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "Hand test", group = "Test")
public final class HandTest extends OpMode {
    public static double servoVal = 0.0;
    Servo hand;

    @Override
    public void init() {
        telemetry = FtcDashboard.getInstance().getTelemetry();
        hand = hardwareMap.get(Servo.class, "hand");
    }

    @Override
    public void loop() {
        // 30 to 150
        hand.setPosition(servoVal/(360.0 * 5.0));
    }

    @Override
    public void stop() {
    }
}